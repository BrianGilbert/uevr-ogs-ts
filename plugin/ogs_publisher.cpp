// ogs_publisher.cpp — see header. The wire layout mirrors
// ogs-ts-unreal's UTelemetryPublisherComponent exactly (same allocation
// order, corpus-locked serializer).
#include "ogs_publisher.h"
#include <ctime>

namespace ogs {

using namespace telemetry;

std::string StripInstanceSuffix(const std::string& name)
{
    const auto us = name.find_last_of('_');
    if (us == std::string::npos || us + 1 == name.size()) return name;
    if (name.find_first_not_of("0123456789", us + 1) != std::string::npos)
        return name; // last segment not purely numeric — not an instance no.
    return name.substr(0, us);
}

void VelocityCheck::Restart()
{
    unexplained_ = {};
    pathMetres_ = 0.0f;
    claimedMetres_ = 0.0f;
    seconds_ = 0.0;
    failures_ = 0;
    frozenInARow_ = 0;
    skippedAsFrozen_ = false;
    hasPrevious_ = false;
}

bool VelocityCheck::Update(double dt, const Vec3& positionM, const Vec3& velocityM)
{
    const auto length = [](const Vec3& v) { return std::sqrt(v.X * v.X + v.Y * v.Y + v.Z * v.Z); };
    if (hasPrevious_)
    {
        const Vec3 moved{ positionM.X - previous_.X, positionM.Y - previous_.Y,
                          positionM.Z - previous_.Z };
        unexplained_.X += moved.X - velocityM.X * (float)dt;
        unexplained_.Y += moved.Y - velocityM.Y * (float)dt;
        unexplained_.Z += moved.Z - velocityM.Z * (float)dt;
        pathMetres_ += length(moved);
        claimedMetres_ += length(velocityM) * (float)dt;
        seconds_ += dt;
    }
    previous_ = positionM;
    hasPrevious_ = true;
    if (seconds_ >= WindowSeconds)
    {
        lastUnexplainedMetres_ = length(unexplained_);
        lastAllowedMetres_ = AllowedErrorOfPath * pathMetres_ + AllowedErrorMetres;
        lastPathMetres_ = pathMetres_;
        lastClaimedMetres_ = claimedMetres_;
        ++windows_;
        const bool failed = lastUnexplainedMetres_ > lastAllowedMetres_;
        const bool still = pathMetres_ < StillPathMetres;
        const bool barely = failed && !still && pathMetres_ < FrozenShareOfClaimed * claimedMetres_;
        if (!still) frozenInARow_ = barely ? frozenInARow_ + 1 : 0;
        skippedAsFrozen_ = failed && (still || (barely && frozenInARow_ <= MaxFrozenWindowsInARow));
        failedLastWindow_ = failed;
        const bool movedEnoughToJudge = pathMetres_ > 2.0f * AllowedErrorMetres;
        if (!failed)
        {
            if (movedEnoughToJudge)
            {
                failures_ = 0;
                trusted_ = true;
            }
        }
        else if (!skippedAsFrozen_ && ++failures_ >= FailuresBeforeDistrust)
        {
            trusted_ = false;
        }
        unexplained_ = {};
        pathMetres_ = 0.0f;
        claimedMetres_ = 0.0f;
        seconds_ = 0.0;
    }
    return trusted_;
}

void Publisher::set_type_label(const char* label)
{
    std::string s = StripInstanceSuffix(label ? label : "");
    if (s != typeLabel_)
    {
        typeLabel_ = std::move(s);
        // object identity changed: a new generation, re-sent at the next tick
        if (discoverySent_) generation_++;
        lastDiscovery_ = -1e18;
    }
}

// Names the default route's interface rather than leaving the choice to the
// OS, whose choice for a group moves to loopback once anything on this host has
// sent to that group over loopback; the stream then stops leaving the machine
// (implementation-udp.md § Network interfaces). Best-effort: with no default
// route the OS chooses. Connecting a UDP socket only looks up the route; nothing
// is sent. 192.0.2.1 is reserved for documentation (RFC 5737).
static void SendOnDefaultRoute(SOCKET sock)
{
    SOCKET probe = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (probe == INVALID_SOCKET) return;
    sockaddr_in remote{};
    remote.sin_family = AF_INET;
    remote.sin_port = htons(9);
    inet_pton(AF_INET, "192.0.2.1", &remote.sin_addr);
    sockaddr_in local{};
    int length = sizeof local;
    if (connect(probe, (const sockaddr*)&remote, sizeof remote) == 0
        && getsockname(probe, (sockaddr*)&local, &length) == 0
        && local.sin_addr.s_addr != htonl(INADDR_ANY)
        && local.sin_addr.S_un.S_un_b.s_b1 != 127)
    {
        setsockopt(sock, IPPROTO_IP, IP_MULTICAST_IF,
                   (const char*)&local.sin_addr, sizeof local.sin_addr);
    }
    closesocket(probe);
}

static std::string LocalHostName()
{
    constexpr DWORD MaxHostNameChars = 256;
    wchar_t wide[MaxHostNameChars];
    DWORD length = MaxHostNameChars;
    if (!GetComputerNameExW(ComputerNameDnsHostname, wide, &length)) return {};
    char utf8[MaxHostNameChars * 3];
    const int bytes = WideCharToMultiByte(CP_UTF8, 0, wide, (int)length, utf8,
                                          (int)sizeof utf8, nullptr, nullptr);
    return std::string(utf8, bytes > 0 ? (size_t)bytes : 0);
}

bool Publisher::start(const PublisherConfig& config)
{
    cfg_ = config;
    host_ = LocalHostName();
    WSADATA wsa{};
    if (WSAStartup(MAKEWORD(2, 2), &wsa) != 0) return false;
    socket_ = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (socket_ == INVALID_SOCKET) return false;
    DWORD ttl = (DWORD)cfg_.ttl;
    setsockopt(socket_, IPPROTO_IP, IP_MULTICAST_TTL,
               (const char*)&ttl, sizeof ttl);
    int loop = 1;
    setsockopt(socket_, IPPROTO_IP, IP_MULTICAST_LOOP,
               (const char*)&loop, sizeof loop);
    dst_.sin_family = AF_INET;
    dst_.sin_port = htons((u_short)cfg_.port);
    inet_pton(AF_INET, cfg_.group, &dst_.sin_addr);
    if (IN_MULTICAST(ntohl(dst_.sin_addr.s_addr))) SendOnDefaultRoute(socket_);

    sessionUs_ = (int64_t)time(nullptr) * 1000000;
    return true;
}

void Publisher::stop()
{
    if (socket_ != INVALID_SOCKET)
    {
        closesocket(socket_);
        socket_ = INVALID_SOCKET;
        WSACleanup();
    }
}

void Publisher::tick(double dt, bool hasPose,
                     const Vec3& posCm, const Quat& quat,
                     bool hasVel, const Vec3& velCm)
{
    clock_ += dt;
    if (clock_ - lastDiscovery_ >= cfg_.discoverySeconds)
    {
        sendDiscovery();
        lastDiscovery_ = clock_;
    }
    if (hasPose)
    {
        // derive dynamics in the standard frame, metres — every tick with
        // a pose, not just at publish cadence, so derivative denominators
        // stay small (UE world cm -> standard m)
        Vec3 std = ToStandard(posCm);
        std.X /= 100.0f; std.Y /= 100.0f; std.Z /= 100.0f;
        Vec3 vel = ToStandard(velCm);
        vel.X /= 100.0f; vel.Y /= 100.0f; vel.Z /= 100.0f;
        Quat stdQ = ToStandard(quat);
        // C-11: nothing is measured while paused; resuming starts the
        // derivation fresh rather than differentiating across the pause
        if (!paused_)
        {
            if (wasPaused_)
            {
                deriver_ = telemetry::BodyDynamicsDeriver{};
                velocityCheck_.Restart();
            }
            bool useEngineVelocity = false;
            if (hasVel)
                useEngineVelocity = velocityCheck_.Update(dt, std, vel);
            else
                velocityCheck_.Interrupt();
            if (useEngineVelocity != derivingFromEngine_)
            {
                deriver_ = telemetry::BodyDynamicsDeriver{};
                derivingFromEngine_ = useEngineVelocity;
            }
            deriver_.Sample(dt, std, stdQ, useEngineVelocity, vel);
        }
        // schedule by accumulation: advancing from the previous due time (not
        // the send time) keeps the long-run rate at motionHz whatever the
        // host frame rate; a stall of more than one interval resyncs to now
        const double interval = 1.0 / cfg_.motionHz;
        const double due = lastMotion_ + interval;
        constexpr double motionEarlyShare = 0.25;
        if (clock_ >= due - interval * motionEarlyShare)
        {
            sendMotion(std, stdQ);
            lastMotion_ = (lastMotion_ < -1e17 || clock_ - due > interval) ? clock_ : due;
        }
    }
    else if (hadPose_)
    {
        // pawn loss: the next pose must start fresh — scene changes can
        // land the new pawn near the old world position, which the
        // teleport detector alone would not catch
        deriver_ = telemetry::BodyDynamicsDeriver{};
        velocityCheck_.Restart();
    }
    hadPose_ = hasPose;
    wasPaused_ = paused_;
}

void Publisher::sendDiscovery()
{
    wire_.W.clear();
    ObjectDecl obj;
    obj.Name = cfg_.objectName;
    obj.Location = "local";
    obj.Type = cfg_.objectType;
    obj.TypeLabel = typeLabel_;
    obj.Primary = true;
    ChannelDecl paused;
    paused.Name = "session.paused"; // ratified, C-11; id 0
    paused.Description = "Simulation paused for the player (C-11)";
    paused.Type = schema::ChannelType::Boolean;
    obj.Channels.push_back(paused);
    Environment env{};
    // declare the gravity the derivation actually uses, so consumers
    // scaling tilt cues (deg/g) divide by the sender's real value
    env.Gravity = BodyDynamicsDeriver::Gravity;
    // the one-channel set fits a single datagram; the pager keeps every
    // datagram within the 1,400-byte budget regardless
    for (const auto& page : PaginateDiscovery(1, sessionUs_, cfg_.gameName, env,
                                              { obj }, generation_, kDatagramBudget,
                                              Instance{ "", host_, (float)cfg_.motionHz }))
        send(FrameType::Discovery, page);
    discoverySent_ = true;
}

void Publisher::sendMotion(const Vec3& posStdM, const Quat& stdQ)
{
    MotionObjectInput o;
    o.Name = cfg_.objectName;
    o.Position = posStdM; // already standard frame, metres
    o.Orientation = stdQ;
    ChannelValueInput paused;
    paused.Id = 0; // session.paused
    paused.IsBool = true;
    paused.Boolean = paused_;
    o.Channels.push_back(paused);
    if (cfg_.sendDynamics && !paused_)
    {
        o.HasBodyDynamics = true;
        o.SpecificForce = deriver_.SpecificForce;
        o.AngularVelocity = deriver_.AngularVelocity;
    }
    wire_.W.clear();
    BuildMotion(wire_, clock_, { o }, generation_);
    send(FrameType::Motion, wire_.Wrap(FrameType::Motion));
}

} // namespace ogs
