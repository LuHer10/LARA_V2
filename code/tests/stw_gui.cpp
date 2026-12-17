// stw_gui: web interface to control and tune SteadyWin motors (steadywin.h).
//
//   ./stw_gui [--port 8080] [--host 127.0.0.1] [--can can0]
//
// Then open http://localhost:8080 (from VS Code Remote SSH, forward port 8080).
// By default it only listens on localhost (IPv4 and IPv6); use --host 0.0.0.0
// to allow other computers on the network (anyone who can reach the port can
// move the motor).
//
// Each connection gets its own thread, but motor commands are handled one at a
// time. Don't run it while another program (e.g. main) uses the same motors.

#include "../robot/steadywin.h"
#include "stw_gui_page.h"

#include <arpa/inet.h>
#include <netinet/in.h>
#include <poll.h>
#include <signal.h>
#include <sys/socket.h>
#include <sys/time.h>

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <memory>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

namespace {

constexpr float MAX_STEP_DEG = 45.0f;  // largest allowed single position step
constexpr int SLOW_POLL_MS   = 1000;   // temperature refresh period

struct Gain
{
    const char* key;
    const char* label;
    uint8_t conf;
};

const Gain GAINS[] = {
    {"kp_current",  "KP current",  DEF_KP_CURRENT},
    {"ki_current",  "KI current",  DEF_KI_CURRENT},
    {"kp_speed",    "KP speed",    DEF_KP_SPEED},
    {"ki_speed",    "KI speed",    DEF_KI_SPEED},
    {"kp_position", "KP position", DEF_KP_POSITION},
    {"ki_position", "KI position", DEF_KI_POSITION},
    {"kd_position", "KD position", DEF_KD_POSITION},
};

int64_t nowMs()
{
    using namespace std::chrono;
    return duration_cast<milliseconds>(steady_clock::now().time_since_epoch()).count();
}

// ---------------------------------------------------------------- motors

struct Motor
{
    std::unique_ptr<Steadywin> drv;
    int id = 0;
    int type = 0;
    bool started = false;
    bool comm = false;
    float position = 0.0f;  // deg, from get_position_deg()
    float target = 0.0f;    // deg, last commanded with pos_control_deg()
    float voltage = NAN;
    float temp = NAN;
    int64_t nextSlowMs = 0;
};

SocketCAN* can = nullptr;
std::mutex apiMutex;  // one API request (and CAN exchange) at a time
// Motors stay connected (and keep holding their position) when switching
// between them. Removing one calls Steadywin's destructor, which stops it.
std::map<int, Motor> motors;
Motor* active = nullptr;

void poll(Motor& m)
{
    float pos = m.drv->get_position_deg();
    float volt = 0.0f;
    m.comm = m.drv->retr_indicator(BUS_VOLTAGE, volt) != -1;
    if(!m.comm) return;
    m.position = pos;
    m.voltage = volt;
    if(nowMs() >= m.nextSlowMs)
    {
        float t = 0.0f;
        if(m.drv->retr_indicator(MOTOR_TEMP, t) != -1) m.temp = t;
        m.nextSlowMs = nowMs() + SLOW_POLL_MS;
    }
}

// ---------------------------------------------------------------- HTTP

struct Request
{
    std::string method, path;
    std::map<std::string, std::string> query, headers;
};

struct Response
{
    int status = 200;
    std::string type = "application/json";
    std::string body;
};

std::string urlDecode(const std::string& s)
{
    std::string out;
    for(size_t i = 0; i < s.size(); i++)
    {
        if(s[i] == '+') out += ' ';
        else if(s[i] == '%' && i + 2 < s.size() && isxdigit((unsigned char)s[i+1]) && isxdigit((unsigned char)s[i+2]))
        {
            out += (char)std::stoi(s.substr(i + 1, 2), nullptr, 16);
            i += 2;
        }
        else out += s[i];
    }
    return out;
}

bool readRequest(int fd, Request& req)
{
    std::string data;
    char buf[2048];
    while(data.find("\r\n\r\n") == std::string::npos)
    {
        if(data.size() > 16384) return false;
        ssize_t n = recv(fd, buf, sizeof(buf), 0);
        if(n <= 0) return false;
        data.append(buf, n);
    }

    std::istringstream in(data.substr(0, data.find("\r\n\r\n")));
    std::string line, target, version;
    std::getline(in, line);
    std::istringstream first(line);
    if(!(first >> req.method >> target >> version)) return false;

    size_t q = target.find('?');
    req.path = target.substr(0, q);
    if(q != std::string::npos)
    {
        std::istringstream qs(target.substr(q + 1));
        std::string kv;
        while(std::getline(qs, kv, '&'))
        {
            size_t eq = kv.find('=');
            if(eq == std::string::npos) req.query[urlDecode(kv)] = "";
            else req.query[urlDecode(kv.substr(0, eq))] = urlDecode(kv.substr(eq + 1));
        }
    }

    while(std::getline(in, line))
    {
        if(!line.empty() && line.back() == '\r') line.pop_back();
        size_t colon = line.find(':');
        if(colon == std::string::npos) continue;
        std::string key = line.substr(0, colon), value = line.substr(colon + 1);
        for(char& c : key) c = (char)tolower((unsigned char)c);
        value.erase(0, value.find_first_not_of(" \t"));
        req.headers[key] = value;
    }
    return true;
}

void sendAll(int fd, const std::string& s)
{
    size_t sent = 0;
    while(sent < s.size())
    {
        ssize_t n = send(fd, s.data() + sent, s.size() - sent, MSG_NOSIGNAL);
        if(n <= 0) return;
        sent += n;
    }
}

void sendResponse(int fd, const Response& r)
{
    const char* reason = r.status == 200 ? "OK" : r.status == 403 ? "Forbidden"
                       : r.status == 404 ? "Not Found" : r.status == 405 ? "Method Not Allowed" : "Error";
    std::ostringstream out;
    out << "HTTP/1.1 " << r.status << " " << reason << "\r\n"
        << "Content-Type: " << r.type << "\r\n"
        << "Content-Length: " << r.body.size() << "\r\n"
        << "Cache-Control: no-store\r\n"
        << "Connection: close\r\n\r\n"
        << r.body;
    sendAll(fd, out.str());
}

// Only accept Host names that can't come from DNS rebinding: localhost or an IP.
bool hostAllowed(const Request& req)
{
    auto it = req.headers.find("host");
    if(it == req.headers.end()) return false;
    std::string host = it->second;
    if(!host.empty() && host[0] == '[') return true;  // IPv6 literal
    host = host.substr(0, host.find(':'));
    in_addr addr;
    return host == "localhost" || inet_pton(AF_INET, host.c_str(), &addr) == 1;
}

// ---------------------------------------------------------------- JSON

std::string num(float v)
{
    if(!std::isfinite(v)) return "null";
    char buf[32];
    snprintf(buf, sizeof(buf), "%.4f", v);
    return buf;
}

std::string str(const std::string& s)
{
    std::string out = "\"";
    for(char c : s)
    {
        if(c == '"' || c == '\\') out += '\\';
        if((unsigned char)c < 0x20) continue;
        out += c;
    }
    return out + "\"";
}

Response result(bool ok, const std::string& message, const std::string& extra = "")
{
    Response r;
    r.body = "{\"ok\":" + std::string(ok ? "true" : "false") + ",\"message\":" + str(message)
           + (extra.empty() ? "" : "," + extra) + "}";
    if(!ok) fprintf(stderr, "%s\n", message.c_str());
    return r;
}

bool parseFloat(const Request& req, const char* key, float& out)
{
    auto it = req.query.find(key);
    if(it == req.query.end()) return false;
    char* end = nullptr;
    out = strtof(it->second.c_str(), &end);
    return end != it->second.c_str() && *end == '\0' && std::isfinite(out);
}

bool parseInt(const Request& req, const char* key, long long& out)
{
    auto it = req.query.find(key);
    if(it == req.query.end()) return false;
    char* end = nullptr;
    out = strtoll(it->second.c_str(), &end, 10);
    return end != it->second.c_str() && *end == '\0';
}

std::string motorName(const Motor& m)
{
    return "Motor " + std::to_string(m.id);
}

// ---------------------------------------------------------------- API

Response apiState()
{
    if(active) poll(*active);
    std::ostringstream o;
    o << "{\"connected\":" << (active ? "true" : "false")
      << ",\"maxStep\":" << num(MAX_STEP_DEG);
    if(active)
    {
        const Motor& m = *active;
        o << ",\"id\":" << m.id << ",\"type\":" << m.type
          << ",\"started\":" << (m.started ? "true" : "false")
          << ",\"comm\":" << (m.comm ? "true" : "false")
          << ",\"position\":" << num(m.position)
          << ",\"target\":" << num(m.target)
          << ",\"voltage\":" << num(m.voltage)
          << ",\"temp\":" << num(m.temp);
    }
    o << ",\"motors\":[";
    bool first = true;
    for(auto& [id, m] : motors)
    {
        o << (first ? "" : ",") << "{\"id\":" << id << ",\"started\":" << (m.started ? "true" : "false") << "}";
        first = false;
    }
    o << "]}";
    Response r;
    r.body = o.str();
    return r;
}

Response apiConnect(const Request& req)
{
    long long id, type;
    if(!parseInt(req, "id", id) || id < 1 || id > 127)
        return result(false, "Motor ID must be a number from 1 to 127");
    if(!parseInt(req, "type", type) || (type != GIM3505_8 && type != GIM4310_36))
        return result(false, "Unknown motor type");

    auto it = motors.find((int)id);
    if(it != motors.end() && it->second.type != type)
    {
        if(it->second.started)
            return result(false, "Motor " + std::to_string(id) + " is running: stop it before changing its type");
        if(active == &it->second) active = nullptr;
        motors.erase(it);
        it = motors.end();
    }

    if(it == motors.end())
    {
        Motor m;
        m.id = (int)id;
        m.type = (int)type;
        m.drv = std::make_unique<Steadywin>(can, m.id, m.type);  // reads position, torque constant, gear ratio
        poll(m);
        if(!m.comm)
        {
            if(active && active->id == id) active = nullptr;
            return result(false, "No reply from motor " + std::to_string(id) + ": check the ID, power and CAN wiring");
        }
        m.target = m.position;
        it = motors.emplace(m.id, std::move(m)).first;
    }

    active = &it->second;
    poll(*active);
    if(!active->started) active->target = active->position;
    return result(true, "Connected to " + motorName(*active) + (active->started ? " (running)" : " (stopped)"));
}

Response apiStart()
{
    if(!active) return result(false, "Connect to a motor first");
    Motor& m = *active;
    poll(m);
    if(!m.comm) return result(false, "No reply from " + motorName(m));

    int r = m.drv->start_motor();
    if(r == -1) return result(false, "No reply to start command from " + motorName(m));
    m.started = true;

    // Hold the current position so the motor doesn't jump to an old target
    m.target = m.position;
    int p = m.drv->pos_control_deg(m.target);
    if(p == -1) return result(false, motorName(m) + " started, but the hold-position command got no reply");
    return result(true, motorName(m) + " started, holding " + num(m.target) + "°");
}

Response apiStop()
{
    if(!active) return result(false, "Connect to a motor first");
    Motor& m = *active;
    int r = m.drv->stop_motor();
    if(r == -1) return result(false, "No reply to stop command from " + motorName(m) + ": it may still be running");
    m.started = false;
    return result(true, motorName(m) + " stopped");
}

Response apiMove(const Request& req)
{
    if(!active) return result(false, "Connect to a motor first");
    Motor& m = *active;
    if(!m.started) return result(false, "Start the motor before moving it");

    float delta;
    if(!parseFloat(req, "delta", delta)) return result(false, "Invalid step");
    if(std::fabs(delta) > MAX_STEP_DEG + 1e-4f)
        return result(false, "Step too large (max " + num(MAX_STEP_DEG) + "°)");

    float newTarget = m.target + delta;
    int r = m.drv->pos_control_deg(newTarget);
    if(r == -1) return result(false, "No reply from " + motorName(m) + ": target not updated");
    m.target = newTarget;
    return result(true, "Target " + num(m.target) + "°", "\"target\":" + num(m.target));
}

Response apiSync()
{
    if(!active) return result(false, "Connect to a motor first");
    Motor& m = *active;
    poll(m);
    if(!m.comm) return result(false, "No reply from " + motorName(m));
    m.target = m.position;
    if(m.started && m.drv->pos_control_deg(m.target) == -1)
        return result(false, "No reply from " + motorName(m));
    return result(true, "Target set to current position " + num(m.target) + "°");
}

std::string gainJson(const Gain& g)
{
    int32_t value = 0;
    int status = active->drv->retr_config(g.conf, value);
    return "{\"key\":" + str(g.key) + ",\"label\":" + str(g.label)
         + ",\"value\":" + (status == -1 ? std::string("null") : std::to_string(value))
         + ",\"status\":" + std::to_string(status) + "}";
}

Response apiGains()
{
    if(!active) return result(false, "Connect to a motor first");
    std::string list;
    bool allOk = true;
    for(const Gain& g : GAINS)
    {
        std::string j = gainJson(g);
        allOk &= j.find("\"value\":null") == std::string::npos;
        list += (list.empty() ? "" : ",") + j;
    }
    return result(allOk, allOk ? "Gains read from " + motorName(*active)
                               : "Some gains could not be read from " + motorName(*active),
                  "\"gains\":[" + list + "]");
}

Response apiSetGain(const Request& req)
{
    if(!active) return result(false, "Connect to a motor first");
    Motor& m = *active;

    auto key = req.query.find("key");
    const Gain* gain = nullptr;
    for(const Gain& g : GAINS)
        if(key != req.query.end() && key->second == g.key) gain = &g;
    if(!gain) return result(false, "Unknown gain");

    long long value;
    if(!parseInt(req, "value", value) || value < 0 || value > INT32_MAX)
        return result(false, std::string(gain->label) + ": value must be a whole number from 0 to 2147483647");

    int r = m.drv->mod_config(gain->conf, (int32_t)value);
    if(r == -1) return result(false, std::string(gain->label) + ": no reply from " + motorName(m));

    std::string readback = gainJson(*gain);
    if(r != 0)
        return result(false, std::string(gain->label) + ": motor returned status " + std::to_string(r), "\"gain\":" + readback);
    return result(true, std::string(gain->label) + " set to " + std::to_string(value) + " on " + motorName(m),
                  "\"gain\":" + readback);
}

Response apiRefresh()
{
    if(!active) return result(false, "Connect to a motor first");
    int r = active->drv->refresh_config();
    if(r == -1) return result(false, "No reply to refresh config from " + motorName(*active));
    return result(true, "Refresh config sent to " + motorName(*active) + " (returned " + std::to_string(r) + ")");
}

// Reset Config (0x81): restores the motor's factory configuration. This may
// reset more than the gains (e.g. CAN ID or zero position), so it is only
// allowed while the motor is stopped, and the page asks for confirmation.
Response apiReset()
{
    if(!active) return result(false, "Connect to a motor first");
    Motor& m = *active;
    if(m.started) return result(false, "Stop " + motorName(m) + " before resetting it to factory defaults");

    int r = m.drv->reset_config();
    if(r == -1) return result(false, "No reply to reset config from " + motorName(m));

    poll(m);
    if(!m.comm)
        return result(false, "Reset config sent to " + motorName(m) + " (returned " + std::to_string(r)
                      + "), but it no longer replies: its CAN ID may have changed");
    m.target = m.position;
    return result(true, "Reset config sent to " + motorName(m) + " (returned " + std::to_string(r) + ")");
}

Response handle(const Request& req)
{
    Response r;
    if(!hostAllowed(req))
    {
        r.status = 403;
        r.body = "{\"ok\":false,\"message\":\"Host not allowed\"}";
        return r;
    }

    if(req.method == "GET")
    {
        if(req.path == "/")
        {
            r.type = "text/html; charset=utf-8";
            r.body = STW_GUI_PAGE;
            return r;
        }
        if(req.path == "/api/state") return apiState();
        if(req.path == "/api/gains") return apiGains();
    }
    else if(req.method == "POST")
    {
        // A custom header can't be sent cross-site without CORS approval,
        // so other web pages can't move the motor through the browser.
        auto h = req.headers.find("x-stw");
        if(h == req.headers.end() || h->second != "1")
        {
            r.status = 403;
            r.body = "{\"ok\":false,\"message\":\"Missing X-STW header\"}";
            return r;
        }
        if(req.path == "/api/connect") return apiConnect(req);
        if(req.path == "/api/start")   return apiStart();
        if(req.path == "/api/stop")    return apiStop();
        if(req.path == "/api/move")    return apiMove(req);
        if(req.path == "/api/sync")    return apiSync();
        if(req.path == "/api/gain")    return apiSetGain(req);
        if(req.path == "/api/refresh") return apiRefresh();
        if(req.path == "/api/reset")   return apiReset();
    }
    else
    {
        r.status = 405;
        r.body = "{\"ok\":false,\"message\":\"Method not allowed\"}";
        return r;
    }
    r.status = 404;
    r.body = "{\"ok\":false,\"message\":\"Not found\"}";
    return r;
}

void serveClient(int client)
{
    timeval tv{5, 0};
    setsockopt(client, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    setsockopt(client, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
    Request req;
    if(readRequest(client, req))
    {
        Response resp;
        {
            std::lock_guard<std::mutex> lock(apiMutex);
            resp = handle(req);
        }
        sendResponse(client, resp);
    }
    close(client);
}

// Opens a listening socket on an IPv4 or IPv6 address; returns -1 on failure.
int listenOn(const std::string& host, int port)
{
    sockaddr_storage ss{};
    socklen_t len;
    int family;
    auto* v4 = (sockaddr_in*)&ss;
    auto* v6 = (sockaddr_in6*)&ss;
    if(inet_pton(AF_INET, host.c_str(), &v4->sin_addr) == 1)
    {
        family = v4->sin_family = AF_INET;
        v4->sin_port = htons(port);
        len = sizeof(sockaddr_in);
    }
    else if(inet_pton(AF_INET6, host.c_str(), &v6->sin6_addr) == 1)
    {
        family = v6->sin6_family = AF_INET6;
        v6->sin6_port = htons(port);
        len = sizeof(sockaddr_in6);
    }
    else
    {
        fprintf(stderr, "Invalid address: %s\n", host.c_str());
        return -1;
    }

    int fd = socket(family, SOCK_STREAM, 0);
    if(fd < 0) return -1;
    int yes = 1;
    setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &yes, sizeof(yes));
    if(family == AF_INET6)
    {
        int v6only = host == "::" ? 0 : 1;  // "::" also accepts IPv4
        setsockopt(fd, IPPROTO_IPV6, IPV6_V6ONLY, &v6only, sizeof(v6only));
    }
    if(bind(fd, (sockaddr*)&ss, len) < 0 || listen(fd, 16) < 0)
    {
        fprintf(stderr, "Unable to listen on %s port %d: %s\n", host.c_str(), port, strerror(errno));
        close(fd);
        return -1;
    }
    return fd;
}

} // namespace

int main(int argc, char** argv)
{
    int port = 8080;
    std::string host;  // empty = localhost (127.0.0.1 and ::1)
    std::string canName = "can0";
    for(int i = 1; i < argc; i++)
    {
        std::string a = argv[i];
        if(a == "--port" && i + 1 < argc) port = atoi(argv[++i]);
        else if(a == "--host" && i + 1 < argc) host = argv[++i];
        else if(a == "--can" && i + 1 < argc) canName = argv[++i];
        else
        {
            fprintf(stderr, "Usage: %s [--port 8080] [--host ADDRESS] [--can can0]\n", argv[0]);
            return 1;
        }
    }

    signal(SIGPIPE, SIG_IGN);

    SocketCAN bus(canName);
    if(!bus.open())
    {
        fprintf(stderr, "Failed to open CAN interface %s\n", canName.c_str());
        return 1;
    }
    bus.setNonBlocking(true);
    can = &bus;

    // Default: localhost only, on IPv4 and IPv6 ("localhost" may resolve to either)
    std::vector<int> listeners;
    std::vector<std::string> hosts = host.empty() ? std::vector<std::string>{"127.0.0.1", "::1"}
                                                  : std::vector<std::string>{host};
    for(const std::string& h : hosts)
    {
        int fd = listenOn(h, port);
        if(fd >= 0) listeners.push_back(fd);
    }
    if(listeners.empty())
    {
        fprintf(stderr, "Web server not started\n");
        return 1;
    }

    if(host.empty()) printf("SteadyWin GUI on http://localhost:%d  (CAN: %s)\n", port, canName.c_str());
    else printf("SteadyWin GUI listening on %s port %d  (CAN: %s)\n", host.c_str(), port, canName.c_str());
    printf("From VS Code Remote SSH: forward port %d and open http://localhost:%d\n", port, port);
    printf("Ctrl+C exits without stopping the motors: use Stop in the page to release them.\n");
    fflush(stdout);

    std::vector<pollfd> fds;
    for(int fd : listeners) fds.push_back({fd, POLLIN, 0});
    for(;;)
    {
        if(poll(fds.data(), fds.size(), -1) < 0) continue;
        for(const pollfd& p : fds)
        {
            if(!(p.revents & POLLIN)) continue;
            int client = accept(p.fd, nullptr, nullptr);
            if(client >= 0) std::thread(serveClient, client).detach();
        }
    }
}
