// Behavior matches scripts/voice_goal_router.py.
// Place coordinates come from the private ~places parameter.
// Substring matching walks places in parameter-server insertion order.
// XmlRpcValue stores structs in std::map, which sorts keys, so the order is
// read from the getParam XML before that sort.

#include <ros/ros.h>
#include <ros/master.h>
#include <ros/this_node.h>
#include <geometry_msgs/PoseStamped.h>
#include <std_msgs/String.h>
#include <xmlrpcpp/XmlRpcValue.h>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <map>
#include <netdb.h>
#include <sstream>
#include <string>
#include <sys/socket.h>
#include <unistd.h>
#include <utility>
#include <vector>

namespace {

struct Place {
    double x = 0.0;
    double y = 0.0;
    double yaw = 0.0;
};

struct Utf8 {
    std::uint32_t cp = 0;
    std::size_t next = 0;
};

Utf8 decode_utf8(const std::string& text, std::size_t index) {
    Utf8 out;
    if (index >= text.size()) {
        out.next = index;
        return out;
    }
    const unsigned char c0 = static_cast<unsigned char>(text[index]);
    if (c0 < 0x80) {
        out.cp = c0;
        out.next = index + 1;
        return out;
    }
    std::size_t need = 0;
    if ((c0 & 0xE0) == 0xC0) {
        out.cp = c0 & 0x1F;
        need = 1;
    } else if ((c0 & 0xF0) == 0xE0) {
        out.cp = c0 & 0x0F;
        need = 2;
    } else if ((c0 & 0xF8) == 0xF0) {
        out.cp = c0 & 0x07;
        need = 3;
    } else {
        out.cp = c0;
        out.next = index + 1;
        return out;
    }
    if (index + need >= text.size()) {
        out.cp = c0;
        out.next = text.size();
        return out;
    }
    for (std::size_t i = 1; i <= need; ++i) {
        const unsigned char cx = static_cast<unsigned char>(text[index + i]);
        if ((cx & 0xC0) != 0x80) {
            out.cp = c0;
            out.next = index + 1;
            return out;
        }
        out.cp = (out.cp << 6) | (cx & 0x3F);
    }
    out.next = index + need + 1;
    return out;
}

bool is_word(std::uint32_t cp) {
    if (cp < 128) {
        return std::isalnum(static_cast<unsigned char>(cp)) || cp == '_';
    }
    if (cp == 0x3000) {
        return false;
    }
    if (cp >= 0xFF00 && cp <= 0xFF65) {
        return false;
    }
    if (cp >= 0x2000 && cp <= 0x206F) {
        return false;
    }
    if (cp >= 0x3001 && cp <= 0x303F) {
        return false;
    }
    return true;
}

char ascii_lower(char ch) {
    if (ch >= 'A' && ch <= 'Z') {
        return static_cast<char>(ch - 'A' + 'a');
    }
    return ch;
}

std::string normalize_text(const std::string& text) {
    std::string lowered;
    lowered.reserve(text.size());
    for (char ch : text) {
        lowered.push_back(ascii_lower(ch));
    }
    std::string spaced;
    for (std::size_t i = 0; i < lowered.size();) {
        const Utf8 tok = decode_utf8(lowered, i);
        if (is_word(tok.cp)) {
            spaced.append(lowered, i, tok.next - i);
        } else {
            spaced.push_back(' ');
        }
        if (tok.next <= i) {
            break;
        }
        i = tok.next;
    }
    std::string collapsed;
    bool pending = false;
    bool any = false;
    for (char ch : spaced) {
        if (ch == ' ' || ch == '\t' || ch == '\n' || ch == '\r') {
            pending = any;
            continue;
        }
        if (pending) {
            collapsed.push_back(' ');
            pending = false;
        }
        collapsed.push_back(ch);
        any = true;
    }
    return collapsed;
}

std::string trim_copy(const std::string& text) {
    std::size_t begin = 0;
    while (begin < text.size() && std::isspace(static_cast<unsigned char>(text[begin]))) {
        ++begin;
    }
    std::size_t end = text.size();
    while (end > begin && std::isspace(static_cast<unsigned char>(text[end - 1]))) {
        --end;
    }
    return text.substr(begin, end - begin);
}

bool starts_with(const std::string& text, const std::string& prefix) {
    return text.size() >= prefix.size() && text.compare(0, prefix.size(), prefix) == 0;
}

std::string extract_target_phrase(const std::string& utterance) {
    const std::string raw = trim_copy(utterance);
    if (raw.empty()) {
        return "";
    }
    const char* raw_prefixes[] = {"去到", "去", "前往", "导航到", "带我去"};
    for (const char* prefix : raw_prefixes) {
        const std::string p(prefix);
        if (starts_with(raw, p)) {
            return trim_copy(raw.substr(p.size()));
        }
    }
    const std::string normalized = normalize_text(raw);
    if (normalized.empty()) {
        return "";
    }
    const char* prefixes[] = {
        "go to ", "navigate to ", "move to ", "take me to ", "go ", "navigate ", "move "};
    for (const char* prefix : prefixes) {
        const std::string p(prefix);
        if (starts_with(normalized, p)) {
            return trim_copy(normalized.substr(p.size()));
        }
    }
    return normalized;
}

std::string canonicalize_place_name(const std::string& raw) {
    std::string text = normalize_text(raw);
    const std::string bed = "bed room";
    const std::string hall_room = "hall room";
    for (std::string::size_type pos = 0; (pos = text.find(bed, pos)) != std::string::npos;) {
        text.replace(pos, bed.size(), "bedroom");
    }
    for (std::string::size_type pos = 0; (pos = text.find(hall_room, pos)) != std::string::npos;) {
        text.replace(pos, hall_room.size(), "hall");
    }
    const std::map<std::string, std::string> aliases = {
        {"meeting room", "meeting_room"},
        {"meetingroom", "meeting_room"},
        {"living room", "living_room"},
        {"livingroom", "living_room"},
        {"bedroom", "bedroom"},
        {"kitchen", "kitchen"},
        {"balcony", "balcony"},
        {"balcoy", "balcony"},
        {"hall", "hall"},
        {"hallway", "hall"},
        {"厨房", "kitchen"},
        {"会议室", "meeting_room"},
        {"会议厅", "meeting_room"},
        {"客厅", "living_room"},
        {"起居室", "living_room"},
        {"阳台", "balcony"},
        {"卧室", "bedroom"},
        {"卧房", "bedroom"},
        {"大厅", "hall"},
        {"大堂", "hall"},
        {"走廊", "hall"},
    };
    const auto found = aliases.find(text);
    if (found != aliases.end()) {
        return found->second;
    }
    std::string underscored = text;
    for (char& ch : underscored) {
        if (ch == ' ') {
            ch = '_';
        }
    }
    const auto second = aliases.find(underscored);
    if (second != aliases.end()) {
        return second->second;
    }
    return underscored;
}

bool as_number(const XmlRpc::XmlRpcValue& value, double fallback, double* out) {
    if (value.getType() == XmlRpc::XmlRpcValue::TypeDouble) {
        *out = static_cast<double>(value);
        return true;
    }
    if (value.getType() == XmlRpc::XmlRpcValue::TypeInt) {
        *out = static_cast<int>(value);
        return true;
    }
    if (value.getType() == XmlRpc::XmlRpcValue::TypeInvalid) {
        *out = fallback;
        return true;
    }
    return false;
}

std::string xml_escape(const std::string& text) {
    std::string out;
    for (char ch : text) {
        if (ch == '&') {
            out += "&amp;";
        } else if (ch == '<') {
            out += "&lt;";
        } else if (ch == '>') {
            out += "&gt;";
        } else {
            out.push_back(ch);
        }
    }
    return out;
}

std::string master_get_param_xml(const std::string& caller, const std::string& key) {
    const std::string host = ros::master::getHost();
    const int port = static_cast<int>(ros::master::getPort());
    const std::string body =
        "<?xml version=\"1.0\"?><methodCall><methodName>getParam</methodName><params>"
        "<param><value><string>" + xml_escape(caller) + "</string></value></param>"
        "<param><value><string>" + xml_escape(key) + "</string></value></param>"
        "</params></methodCall>";
    std::ostringstream request;
    request << "POST /RPC2 HTTP/1.0\r\nHost: " << host << ":" << port
            << "\r\nContent-Type: text/xml\r\nContent-Length: " << body.size()
            << "\r\n\r\n" << body;

    addrinfo hints = {};
    hints.ai_family = AF_UNSPEC;
    hints.ai_socktype = SOCK_STREAM;
    addrinfo* result = nullptr;
    if (getaddrinfo(host.c_str(), std::to_string(port).c_str(), &hints, &result) != 0) {
        return {};
    }
    int fd = -1;
    for (addrinfo* it = result; it != nullptr; it = it->ai_next) {
        fd = ::socket(it->ai_family, it->ai_socktype, it->ai_protocol);
        if (fd < 0) {
            continue;
        }
        if (::connect(fd, it->ai_addr, it->ai_addrlen) == 0) {
            break;
        }
        ::close(fd);
        fd = -1;
    }
    freeaddrinfo(result);
    if (fd < 0) {
        return {};
    }
    const std::string bytes = request.str();
    std::size_t sent = 0;
    while (sent < bytes.size()) {
        const ssize_t n = ::send(fd, bytes.data() + sent, bytes.size() - sent, 0);
        if (n <= 0) {
            ::close(fd);
            return {};
        }
        sent += static_cast<std::size_t>(n);
    }
    std::string response;
    char buf[4096];
    while (true) {
        const ssize_t n = ::recv(fd, buf, sizeof(buf), 0);
        if (n <= 0) {
            break;
        }
        response.append(buf, static_cast<std::size_t>(n));
    }
    ::close(fd);
    return response;
}

std::vector<std::string> struct_names_at_depth_one(const std::string& xml) {
    std::vector<std::string> keys;
    int depth = 0;
    for (std::size_t i = 0; i < xml.size();) {
        if (xml.compare(i, 8, "<struct>") == 0) {
            ++depth;
            i += 8;
            continue;
        }
        if (xml.compare(i, 9, "</struct>") == 0) {
            --depth;
            i += 9;
            continue;
        }
        if (depth == 1 && xml.compare(i, 6, "<name>") == 0) {
            const std::size_t end = xml.find("</name>", i + 6);
            if (end == std::string::npos) {
                break;
            }
            keys.push_back(xml.substr(i + 6, end - (i + 6)));
            i = end + 7;
            continue;
        }
        ++i;
    }
    return keys;
}

std::vector<std::string> places_key_order(const std::string& param_name) {
    const std::string xml = master_get_param_xml(ros::this_node::getName(), param_name);
    std::vector<std::string> keys = struct_names_at_depth_one(xml);
    if (keys.empty() && !xml.empty()) {
        const std::size_t shown = std::min<std::size_t>(xml.size(), 240);
        ROS_WARN("[voice_goal_router] getParam XML had no place keys: %s",
                 xml.substr(0, shown).c_str());
    }
    return keys;
}

std::vector<std::pair<std::string, Place>> load_places(const ros::NodeHandle& nh) {
    std::vector<std::pair<std::string, Place>> places;
    XmlRpc::XmlRpcValue raw;
    if (!nh.getParam("places", raw)) {
        return places;
    }
    if (raw.getType() != XmlRpc::XmlRpcValue::TypeStruct) {
        ROS_WARN("[voice_goal_router] ~places is not a dict; got %d", static_cast<int>(raw.getType()));
        return places;
    }
    for (XmlRpc::XmlRpcValue::iterator it = raw.begin(); it != raw.end(); ++it) {
        const std::string key = it->first;
        if (it->second.getType() != XmlRpc::XmlRpcValue::TypeStruct) {
            ROS_WARN("[voice_goal_router] place '%s' must be a dict; got %d",
                     key.c_str(), static_cast<int>(it->second.getType()));
            continue;
        }
        XmlRpc::XmlRpcValue& entry = it->second;
        Place place;
        double x = 0.0;
        double y = 0.0;
        double yaw = 0.0;
        bool ok = true;
        if (entry.hasMember("x")) {
            ok = as_number(entry["x"], 0.0, &x);
        }
        if (ok && entry.hasMember("y")) {
            ok = as_number(entry["y"], 0.0, &y);
        }
        if (ok && entry.hasMember("yaw")) {
            ok = as_number(entry["yaw"], 0.0, &yaw);
        }
        if (!ok) {
            ROS_WARN("[voice_goal_router] invalid place '%s': bad number", key.c_str());
            continue;
        }
        place.x = x;
        place.y = y;
        place.yaw = yaw;
        places.emplace_back(key, place);
    }
    const std::vector<std::string> order = places_key_order(nh.resolveName("places"));
    if (order.empty()) {
        ROS_WARN("[voice_goal_router] could not read ~places key order; using XmlRpc key order");
        return places;
    }
    std::vector<std::pair<std::string, Place>> ordered;
    ordered.reserve(places.size());
    for (const std::string& key : order) {
        for (auto it = places.begin(); it != places.end(); ++it) {
            if (it->first == key) {
                ordered.push_back(*it);
                places.erase(it);
                break;
            }
        }
    }
    ordered.insert(ordered.end(), places.begin(), places.end());
    return ordered;
}

std::string find_place(const std::vector<std::pair<std::string, Place>>& places,
                       const std::string& utterance) {
    const std::string target = canonicalize_place_name(extract_target_phrase(utterance));
    if (target.empty()) {
        return "";
    }
    for (const auto& item : places) {
        if (item.first == target) {
            return item.first;
        }
    }
    const std::string normalized = normalize_text(utterance);
    for (const auto& item : places) {
        std::string key_norm = normalize_text(item.first);
        for (char& ch : key_norm) {
            if (ch == '_') {
                ch = ' ';
            }
        }
        if (!key_norm.empty() && normalized.find(key_norm) != std::string::npos) {
            return item.first;
        }
    }
    return "";
}

geometry_msgs::PoseStamped make_pose(const std::string& frame_id, const Place& place) {
    geometry_msgs::PoseStamped msg;
    msg.header.stamp = ros::Time::now();
    msg.header.frame_id = frame_id;
    msg.pose.position.x = place.x;
    msg.pose.position.y = place.y;
    msg.pose.position.z = 0.0;
    const double half = 0.5 * place.yaw;
    msg.pose.orientation.x = 0.0;
    msg.pose.orientation.y = 0.0;
    msg.pose.orientation.z = std::sin(half);
    msg.pose.orientation.w = std::cos(half);
    return msg;
}

class VoiceGoalRouter {
public:
    VoiceGoalRouter() : private_nh_("~") {
        private_nh_.param("voice_topic", voice_topic_, std::string("/voice/text"));
        private_nh_.param("goal_topic", goal_topic_, std::string("/move_base_simple/goal"));
        private_nh_.param("frame_id", frame_id_, std::string("map"));
        places_ = load_places(private_nh_);
        ROS_INFO("[voice_goal_router] loaded %d places", static_cast<int>(places_.size()));
        if (!places_.empty()) {
            std::vector<std::string> names;
            names.reserve(places_.size());
            for (const auto& item : places_) {
                names.push_back(item.first);
            }
            std::sort(names.begin(), names.end());
            std::ostringstream joined;
            for (std::size_t i = 0; i < names.size(); ++i) {
                if (i != 0) {
                    joined << ", ";
                }
                joined << names[i];
            }
            ROS_INFO("[voice_goal_router] places: %s", joined.str().c_str());
        }
        ros::NodeHandle nh;
        goal_pub_ = nh.advertise<geometry_msgs::PoseStamped>(goal_topic_, 1, true);
        sub_ = nh.subscribe(voice_topic_, 10, &VoiceGoalRouter::on_text, this);
        ROS_INFO("[voice_goal_router] listening on %s; publishing goals to %s (frame=%s)",
                 voice_topic_.c_str(), goal_topic_.c_str(), frame_id_.c_str());
    }

private:
    void on_text(const std_msgs::String::ConstPtr& msg) {
        const std::string utterance = msg->data;
        const std::string place_key = find_place(places_, utterance);
        if (place_key.empty()) {
            ROS_WARN("[voice_goal_router] no place matched for: '%s'", utterance.c_str());
            return;
        }
        const Place* place = nullptr;
        for (const auto& item : places_) {
            if (item.first == place_key) {
                place = &item.second;
                break;
            }
        }
        if (place == nullptr) {
            ROS_WARN("[voice_goal_router] matched place '%s' missing data", place_key.c_str());
            return;
        }
        goal_pub_.publish(make_pose(frame_id_, *place));
        ROS_INFO("[voice_goal_router] goal sent: %s -> x=%.3f y=%.3f yaw=%.3f",
                 place_key.c_str(), place->x, place->y, place->yaw);
    }

    ros::NodeHandle private_nh_;
    std::string voice_topic_;
    std::string goal_topic_;
    std::string frame_id_;
    std::vector<std::pair<std::string, Place>> places_;
    ros::Publisher goal_pub_;
    ros::Subscriber sub_;
};

}  // namespace

int main(int argc, char** argv) {
    ros::init(argc, argv, "voice_goal_router");
    ros::NodeHandle nh;
    VoiceGoalRouter router;
    ros::spin();
    return 0;
}
