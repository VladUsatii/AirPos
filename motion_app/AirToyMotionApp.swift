import AppKit
import CoreMotion
import Darwin
import Foundation

func wallNowNs() -> UInt64 {
    var ts = timespec()
    clock_gettime(CLOCK_REALTIME, &ts)
    return UInt64(ts.tv_sec) * 1_000_000_000 + UInt64(ts.tv_nsec)
}

func monoNowNs() -> UInt64 {
    struct Static {
        static let timebase: mach_timebase_info_data_t = {
            var tb = mach_timebase_info_data_t()
            mach_timebase_info(&tb)
            return tb
        }()
    }
    let t = mach_continuous_time()
    let tb = Static.timebase
    return t &* UInt64(tb.numer) / UInt64(tb.denom)
}

func jsonFinite(_ x: Double) -> Any {
    x.isFinite ? NSNumber(value: x) : NSNull()
}

func emitLine(_ s: String) {
    fputs(s, stdout)
    fputc(0x0A, stdout)
    fflush(stdout)
}

func jsonLine(_ obj: [String: Any]) -> String {
    guard JSONSerialization.isValidJSONObject(obj),
          let data = try? JSONSerialization.data(withJSONObject: obj, options: []),
          let s = String(data: data, encoding: .utf8) else {
        return #"{"type":"json_error"}"#
    }
    return s
}

final class ClientState {
    let fd: Int32
    var groups: Set<String> = ["all"]
    var streaming: Bool = false
    var rateHz: Double? = nil
    var lastSentMonoNs: UInt64 = 0

    init(fd: Int32) {
        self.fd = fd
    }
}

final class UnixJSONSocketServer {
    private let path: String
    private let stateQueue = DispatchQueue(label: "com.usatii.airtoy.motion.socket.state")
    private let acceptQueue = DispatchQueue(label: "com.usatii.airtoy.motion.socket.accept")
    private let readQueue = DispatchQueue(label: "com.usatii.airtoy.motion.socket.read", attributes: .concurrent)

    private var listenFD: Int32 = -1
    private var clients: [Int32: ClientState] = [:]
    private var accepting = false
    private var latestMotion: [String: Any]?

    init(path: String) {
        self.path = path
    }

    deinit {
        stop()
    }

    func start() throws {
        stop()
        unlink(path)

        let fd = socket(AF_UNIX, SOCK_STREAM, 0)
        if fd < 0 {
            throw NSError(
                domain: NSPOSIXErrorDomain,
                code: Int(errno),
                userInfo: [NSLocalizedDescriptionKey: "socket(AF_UNIX) failed"]
            )
        }

        var yes: Int32 = 1
        _ = setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &yes, socklen_t(MemoryLayout<Int32>.size))
        _ = setsockopt(fd, SOL_SOCKET, SO_NOSIGPIPE, &yes, socklen_t(MemoryLayout<Int32>.size))

        var addr = sockaddr_un()
        addr.sun_family = sa_family_t(AF_UNIX)

        let maxLen = MemoryLayout.size(ofValue: addr.sun_path)
        let utf8 = Array(path.utf8)
        if utf8.count >= maxLen {
            close(fd)
            throw NSError(
                domain: NSPOSIXErrorDomain,
                code: Int(ENAMETOOLONG),
                userInfo: [NSLocalizedDescriptionKey: "socket path too long"]
            )
        }

        withUnsafeMutablePointer(to: &addr.sun_path) { ptr in
            let raw = UnsafeMutableRawPointer(ptr).assumingMemoryBound(to: CChar.self)
            memset(raw, 0, maxLen)
            for (i, b) in utf8.enumerated() {
                raw[i] = CChar(bitPattern: b)
            }
            raw[utf8.count] = 0
        }

        var bindAddr = addr
        let bindLen = socklen_t(MemoryLayout.size(ofValue: bindAddr))
        let result = withUnsafePointer(to: &bindAddr) {
            $0.withMemoryRebound(to: sockaddr.self, capacity: 1) {
                bind(fd, $0, bindLen)
            }
        }
        if result != 0 {
            let err = errno
            close(fd)
            throw NSError(
                domain: NSPOSIXErrorDomain,
                code: Int(err),
                userInfo: [NSLocalizedDescriptionKey: "bind() failed"]
            )
        }

        if listen(fd, 8) != 0 {
            let err = errno
            close(fd)
            throw NSError(
                domain: NSPOSIXErrorDomain,
                code: Int(err),
                userInfo: [NSLocalizedDescriptionKey: "listen() failed"]
            )
        }

        stateQueue.sync {
            self.listenFD = fd
            self.accepting = true
        }

        acceptQueue.async { [weak self] in
            self?.acceptLoop(fd: fd)
        }
    }

    func stop() {
        var oldListen: Int32 = -1
        var oldClients: [Int32] = []

        stateQueue.sync {
            self.accepting = false
            oldListen = self.listenFD
            self.listenFD = -1
            oldClients = Array(self.clients.keys)
            self.clients.removeAll()
            self.latestMotion = nil
        }

        if oldListen >= 0 {
            shutdown(oldListen, Int32(SHUT_RDWR))
            close(oldListen)
        }

        for fd in oldClients {
            shutdown(fd, Int32(SHUT_RDWR))
            close(fd)
        }

        unlink(path)
    }

    private func acceptLoop(fd: Int32) {
        while true {
            let shouldRun = stateQueue.sync { self.accepting && self.listenFD == fd }
            if !shouldRun { break }

            let clientFD = accept(fd, nil, nil)
            if clientFD >= 0 {
                var yes: Int32 = 1
                _ = setsockopt(clientFD, SOL_SOCKET, SO_NOSIGPIPE, &yes, socklen_t(MemoryLayout<Int32>.size))

                stateQueue.sync {
                    self.clients[clientFD] = ClientState(fd: clientFD)
                }

                readQueue.async { [weak self] in
                    self?.clientReadLoop(fd: clientFD)
                }

                continue
            }

            let err = errno
            if err == EINTR { continue }

            let stillActive = stateQueue.sync { self.accepting && self.listenFD == fd }
            if !stillActive { break }

            usleep(50_000)
        }
    }

    private func clientReadLoop(fd: Int32) {
        var buffer = Data()
        var temp = [UInt8](repeating: 0, count: 4096)

        while true {
            let n: Int = temp.withUnsafeMutableBytes { rawBuf in
                guard let base = rawBuf.baseAddress else { return -1 }
                return Darwin.read(fd, base, rawBuf.count)
            }

            if n > 0 {
                buffer.append(temp, count: n)

                while let nl = buffer.firstIndex(of: 0x0A) {
                    let line = buffer.subdata(in: 0..<nl)
                    buffer.removeSubrange(0...nl)

                    if line.isEmpty { continue }

                    guard let obj = try? JSONSerialization.jsonObject(with: line, options: []),
                          let dict = obj as? [String: Any] else {
                        _ = sendToClient(fd, [
                            "ts_ns": wallNowNs(),
                            "mono_ns": monoNowNs(),
                            "type": "control_error",
                            "error": "invalid_json"
                        ])
                        continue
                    }

                    handleClientMessage(fd: fd, obj: dict)
                }

                continue
            }

            if n == 0 {
                break
            }

            if errno == EINTR {
                continue
            }

            break
        }

        removeClient(fd)
    }

    private func handleClientMessage(fd: Int32, obj: [String: Any]) {
        guard let op = obj["op"] as? String else {
            _ = sendToClient(fd, [
                "ts_ns": wallNowNs(),
                "mono_ns": monoNowNs(),
                "type": "control_error",
                "error": "missing_op"
            ])
            return
        }

        switch op {
        case "hello":
            _ = sendToClient(fd, [
                "ts_ns": wallNowNs(),
                "mono_ns": monoNowNs(),
                "type": "hello",
                "supported_groups": ["all", "quat", "gravity", "rotation_rate", "user_accel"],
                "supported_ops": ["hello", "subscribe", "unsubscribe", "snapshot", "ping"],
            ])

        case "ping":
            _ = sendToClient(fd, [
                "ts_ns": wallNowNs(),
                "mono_ns": monoNowNs(),
                "type": "pong"
            ])

        case "subscribe":
            let groups = Set((obj["groups"] as? [String]) ?? ["all"])
            let rateHz = (obj["rate_hz"] as? NSNumber)?.doubleValue

            var immediate: [String: Any]?

            stateQueue.sync {
                guard let client = self.clients[fd] else { return }
                client.groups = groups
                client.streaming = true
                client.rateHz = rateHz
                client.lastSentMonoNs = 0

                if let latestMotion = self.latestMotion {
                    immediate = Self.filteredMotion(latestMotion, groups: groups, packetType: "motion")
                }
            }

            var ack: [String: Any] = [
                "ts_ns": wallNowNs(),
                "mono_ns": monoNowNs(),
                "type": "control_ack",
                "op": "subscribe",
                "groups": Array(groups).sorted()
            ]
            if let rateHz {
                ack["rate_hz"] = rateHz
            }
            _ = sendToClient(fd, ack)

            if let immediate {
                _ = sendToClient(fd, immediate)
            }

        case "unsubscribe":
            stateQueue.sync {
                guard let client = self.clients[fd] else { return }
                client.streaming = false
                client.lastSentMonoNs = 0
            }

            _ = sendToClient(fd, [
                "ts_ns": wallNowNs(),
                "mono_ns": monoNowNs(),
                "type": "control_ack",
                "op": "unsubscribe"
            ])

        case "snapshot":
            let groups = Set((obj["groups"] as? [String]) ?? ["all"])

            var sample: [String: Any]?
            stateQueue.sync {
                if let latestMotion = self.latestMotion {
                    sample = Self.filteredMotion(latestMotion, groups: groups, packetType: "motion_snapshot")
                }
            }

            if let sample {
                _ = sendToClient(fd, sample)
            } else {
                _ = sendToClient(fd, [
                    "ts_ns": wallNowNs(),
                    "mono_ns": monoNowNs(),
                    "type": "control_error",
                    "error": "no_motion_sample_available"
                ])
            }

        default:
            _ = sendToClient(fd, [
                "ts_ns": wallNowNs(),
                "mono_ns": monoNowNs(),
                "type": "control_error",
                "error": "unknown_op",
                "op": op
            ])
        }
    }

    private func removeClient(_ fd: Int32) {
        var existed = false

        stateQueue.sync {
            if self.clients.removeValue(forKey: fd) != nil {
                existed = true
            }
        }

        if existed {
            shutdown(fd, Int32(SHUT_RDWR))
            close(fd)
        }
    }

    private func sendToClient(_ fd: Int32, _ obj: [String: Any]) -> Bool {
        let line = jsonLine(obj) + "\n"
        guard let data = line.data(using: .utf8) else { return false }

        return data.withUnsafeBytes { rawBuf in
            guard let base = rawBuf.baseAddress else { return false }
            var total = 0

            while total < data.count {
                let n = Darwin.write(fd, base.advanced(by: total), data.count - total)
                if n > 0 {
                    total += n
                    continue
                }
                if n < 0 && errno == EINTR {
                    continue
                }
                return false
            }

            return true
        }
    }

    static func filteredMotion(_ obj: [String: Any], groups: Set<String>, packetType: String) -> [String: Any] {
        let all = groups.contains("all")
        var out: [String: Any] = ["type": packetType]

        for key in ["ts_ns", "mono_ns", "seq", "motion_timestamp_s", "sensor_location_raw"] {
            if let value = obj[key] {
                out[key] = value
            }
        }

        if all || groups.contains("quat") {
            out["quat"] = obj["quat"]
        }
        if all || groups.contains("gravity") {
            out["gravity_g"] = obj["gravity_g"]
        }
        if all || groups.contains("rotation_rate") {
            out["rotation_rate_rad_s"] = obj["rotation_rate_rad_s"]
        }
        if all || groups.contains("user_accel") {
            out["user_accel_g"] = obj["user_accel_g"]
        }

        return out
    }

    func publishMotion(_ obj: [String: Any]) {
        let nowMono = ((obj["mono_ns"] as? NSNumber)?.uint64Value) ?? monoNowNs()

        var packets: [(Int32, [String: Any])] = []

        stateQueue.sync {
            self.latestMotion = obj

            for (_, client) in self.clients {
                guard client.streaming else { continue }

                if let rateHz = client.rateHz, rateHz > 0 {
                    let minDeltaNs = UInt64(1_000_000_000.0 / rateHz)
                    if client.lastSentMonoNs != 0 && nowMono &- client.lastSentMonoNs < minDeltaNs {
                        continue
                    }
                }

                client.lastSentMonoNs = nowMono
                let filtered = Self.filteredMotion(obj, groups: client.groups, packetType: "motion")
                packets.append((client.fd, filtered))
            }
        }

        for (fd, packet) in packets {
            if !sendToClient(fd, packet) {
                removeClient(fd)
            }
        }
    }
}

final class AppDelegate: NSObject, NSApplicationDelegate, CMHeadphoneMotionManagerDelegate {
    private let motionManager = CMHeadphoneMotionManager()
    private let motionQueue = OperationQueue()
    private var socketServer: UnixJSONSocketServer?
    private var socketPath: String = "/tmp/airtoy_motion.sock"
    private var seq: UInt64 = 0

    func applicationDidFinishLaunching(_ notification: Notification) {
        parseArgs()

        motionManager.delegate = self

        emit([
            "ts_ns": wallNowNs(),
            "mono_ns": monoNowNs(),
            "type": "motion_auth_status",
            "status_raw": CMHeadphoneMotionManager.authorizationStatus().rawValue,
        ], publish: false)

        motionQueue.maxConcurrentOperationCount = 1
        motionQueue.qualityOfService = .userInitiated

        do {
            let server = UnixJSONSocketServer(path: socketPath)
            try server.start()
            socketServer = server
            emit([
                "ts_ns": wallNowNs(),
                "mono_ns": monoNowNs(),
                "type": "socket_listening",
                "socket_path": socketPath,
            ], publish: false)
        } catch {
            emit([
                "ts_ns": wallNowNs(),
                "mono_ns": monoNowNs(),
                "type": "socket_error",
                "socket_path": socketPath,
                "error": error.localizedDescription,
            ], publish: false)
            NSApp.terminate(nil)
            return
        }

        guard #available(macOS 14.0, *) else {
            emit([
                "ts_ns": wallNowNs(),
                "mono_ns": monoNowNs(),
                "type": "motion_unavailable",
                "reason": "requires_macOS_14_or_newer",
            ], publish: false)
            return
        }

        emit([
            "ts_ns": wallNowNs(),
            "mono_ns": monoNowNs(),
            "type": "motion_availability",
            "available": motionManager.isDeviceMotionAvailable,
        ], publish: false)

        guard motionManager.isDeviceMotionAvailable else {
            emit([
                "ts_ns": wallNowNs(),
                "mono_ns": monoNowNs(),
                "type": "motion_unavailable",
                "reason": "isDeviceMotionAvailable_false",
            ], publish: false)
            return
        }

        NSApp.activate(ignoringOtherApps: true)

        DispatchQueue.main.asyncAfter(deadline: .now() + 0.25) { [weak self] in
            self?.startMotion()
        }
    }

    @available(macOS 14.0, *)
    private func startMotion() {
        emit([
            "ts_ns": wallNowNs(),
            "mono_ns": monoNowNs(),
            "type": "motion_starting",
        ], publish: false)

        motionManager.startDeviceMotionUpdates(to: motionQueue) { [weak self] motion, error in
            guard let self else { return }

            if let error {
                self.emit([
                    "ts_ns": wallNowNs(),
                    "mono_ns": monoNowNs(),
                    "type": "motion_error",
                    "error": error.localizedDescription,
                ], publish: false)
                return
            }

            guard let motion else { return }

            self.seq += 1
            let q = motion.attitude.quaternion
            let rr = motion.rotationRate
            let gr = motion.gravity
            let ua = motion.userAcceleration

            let obj: [String: Any] = [
                "ts_ns": wallNowNs(),
                "mono_ns": monoNowNs(),
                "type": "motion",
                "seq": self.seq,
                "motion_timestamp_s": jsonFinite(motion.timestamp),
                "sensor_location_raw": motion.sensorLocation.rawValue,
                "quat": [
                    "x": jsonFinite(q.x),
                    "y": jsonFinite(q.y),
                    "z": jsonFinite(q.z),
                    "w": jsonFinite(q.w),
                ],
                "rotation_rate_rad_s": [
                    "x": jsonFinite(rr.x),
                    "y": jsonFinite(rr.y),
                    "z": jsonFinite(rr.z),
                ],
                "gravity_g": [
                    "x": jsonFinite(gr.x),
                    "y": jsonFinite(gr.y),
                    "z": jsonFinite(gr.z),
                ],
                "user_accel_g": [
                    "x": jsonFinite(ua.x),
                    "y": jsonFinite(ua.y),
                    "z": jsonFinite(ua.z),
                ],
            ]

            self.emit(obj, publish: true)
        }

        emit([
            "ts_ns": wallNowNs(),
            "mono_ns": monoNowNs(),
            "type": "motion_started",
            "socket_path": socketPath,
        ], publish: false)
    }

    func headphoneMotionManagerDidConnect(_ manager: CMHeadphoneMotionManager) {
        emit([
            "ts_ns": wallNowNs(),
            "mono_ns": monoNowNs(),
            "type": "headphones_connected",
        ], publish: false)
    }

    func headphoneMotionManagerDidDisconnect(_ manager: CMHeadphoneMotionManager) {
        emit([
            "ts_ns": wallNowNs(),
            "mono_ns": monoNowNs(),
            "type": "headphones_disconnected",
        ], publish: false)
    }

    func applicationWillTerminate(_ notification: Notification) {
        if #available(macOS 14.0, *) {
            motionManager.stopDeviceMotionUpdates()
        }
        socketServer?.stop()
    }

    private func parseArgs() {
        var i = 1
        while i < CommandLine.arguments.count {
            let arg = CommandLine.arguments[i]
            if arg == "--socket", i + 1 < CommandLine.arguments.count {
                socketPath = CommandLine.arguments[i + 1]
                i += 2
            } else {
                i += 1
            }
        }
    }

    private func emit(_ obj: [String: Any], publish: Bool) {
        emitLine(jsonLine(obj))
        if publish {
            socketServer?.publishMotion(obj)
        }
    }
}

signal(SIGPIPE, SIG_IGN)

let app = NSApplication.shared
app.setActivationPolicy(.regular)

let delegate = AppDelegate()
app.delegate = delegate
app.run()