// The Python launcher configures the serial port and passes its open descriptor.
import AppKit

private enum DriveMode: String {
    case pwm = "PWM"
    case rpm = "RPM"

    var limit: Int { self == .rpm ? 35 : 100 }
    var unit: String { self == .rpm ? " RPM" : "%" }
}

final class DriveWindow: NSWindow, NSWindowDelegate {
    let fd: Int32
    let status = NSTextField(labelWithString: "정지")
    let targetSpeeds = NSTextField(labelWithString: "바퀴 목표 PWM%")
    let speeds = NSTextField(labelWithString: "실측 RPM 수신 대기")
    let outputs = NSTextField(labelWithString: "적용 PWM 수신 대기")
    let wheels = ["front_left", "front_right", "rear_left", "rear_right"]
    // Physical key codes keep the controls usable with Korean input selected.
    // Signed half-steps in front-left, front-right, rear-left, rear-right order.
    let targets: [UInt16: (name: String, factors: [Int])] = [
        13: ("W", [2, 2, 2, 2]),
        1: ("S", [-2, -2, -2, -2]),
        0: ("A", [1, 2, 1, 2]),
        2: ("D", [2, 1, 2, 1]),
        12: ("Q", [-2, 2, 2, -2]),
        14: ("E", [2, -2, -2, 2]),
        6: ("Z", [-2, 2, -2, 2]),
        7: ("X", [2, -2, 2, -2]),
    ]
    private var mode = DriveMode.pwm
    var configuredTarget = 0
    var motionStatus = "정지"
    var held = Set<UInt16>()
    var active: UInt16?
    var input = Data()
    var measured = [String: (String, TimeInterval)]()
    var applied = [String: (String, TimeInterval)]()
    var lastTick = ProcessInfo.processInfo.systemUptime
    let holdInterval = 0.05
    var nextHold = 0.0
    var ackDeadline: TimeInterval?
    var nextLog = 0.0
    var previousLog = ""
    var failed = false

    init(port: Int32) {
        fd = port
        super.init(contentRect: NSRect(x: 0, y: 0, width: 620, height: 300),
                   styleMask: [.titled, .closable, .miniaturizable],
                   backing: .buffered, defer: false)
        title = "Jetsoncar 키보드 주행"
        isReleasedWhenClosed = false
        delegate = self
        let keys = NSTextField(labelWithString: "W 전진     S 후진     A 좌회전     D 우회전")
        let strafe = NSTextField(labelWithString: "Q 왼쪽 횡이동    E 오른쪽 횡이동")
        let turn = NSTextField(labelWithString: "Z 제자리 좌회전    X 제자리 우회전    Space 정지")
        let adjust = NSTextField(labelWithString: "M 모드 전환    J 목표 −5    K 목표 +5")
        let labels = [keys, strafe, turn, adjust, status, targetSpeeds, outputs, speeds]
        let stack = NSStackView(views: labels)
        stack.orientation = .vertical
        stack.alignment = .leading
        stack.spacing = 12
        for label in labels {
            label.font = .systemFont(ofSize: 17)
            label.textColor = .labelColor
        }
        stack.translatesAutoresizingMaskIntoConstraints = false
        let view = contentView!
        view.addSubview(stack)
        NSLayoutConstraint.activate([
            stack.leadingAnchor.constraint(equalTo: view.leadingAnchor, constant: 20),
            stack.centerYAnchor.constraint(equalTo: view.centerYAnchor)
        ])
        updateStatus()
        center()
    }

    func send(_ command: String) {
        guard !failed else { return }
        let line = Array((command + "\r\n").utf8)
        let count = line.withUnsafeBytes { Darwin.write(fd, $0.baseAddress, $0.count) }
        if count != line.count { disconnect() }
    }

    func disconnect() {
        if failed { return }
        failed = true
        active = nil
        fputs("USB 시리얼 연결 오류로 주행 창을 종료합니다.\n", stderr)
        NSApp.terminate(nil)
    }

    func targetValues() -> [Int] {
        guard let key = active, let factors = targets[key]?.factors else { return [0, 0, 0, 0] }
        // The factors are signed half-steps; both protocols use tenths.
        return factors.map { $0 * configuredTarget * 5 }
    }

    func updateStatus() {
        status.stringValue = "\(motionStatus)   모드 \(mode.rawValue)   설정 \(configuredTarget)\(mode.unit)"
        let values = targetValues().map { String(format: "%.1f", Double($0) / 10.0) }
        let label = mode == .rpm ? "목표 RPM" : "목표 PWM%"
        targetSpeeds.stringValue = "\(label)   앞(좌/우) \(values[0]) / \(values[1])    뒤(좌/우) \(values[2]) / \(values[3])"
    }

    func stop(_ reason: String = "정지") {
        active = nil
        ackDeadline = nil
        motionStatus = reason
        updateStatus()
        send("STOP")
    }

    func sendDriveTarget() {
        guard let key = active, let name = targets[key]?.name else { return }
        motionStatus = configuredTarget == 0 ? "정지" : name
        updateStatus()
        if configuredTarget == 0 {
            ackDeadline = nil
            send("STOP")
            return
        }
        let now = ProcessInfo.processInfo.systemUptime
        ackDeadline = now + 0.35
        nextHold = now + holdInterval
        let values = targetValues().map { String($0) }.joined(separator: " ")
        send("\(mode.rawValue) \(values)")
    }

    override func keyDown(with event: NSEvent) {
        let key = event.keyCode
        guard !event.isARepeat else { return }
        if key == 46 {  // M: stop, then switch PWM/RPM mode.
            mode = mode == .pwm ? .rpm : .pwm
            configuredTarget = 0
            stop()
            return
        }
        if key == 38 || key == 40 {
            let adjusted = min(mode.limit, max(0, configuredTarget + (key == 40 ? 5 : -5)))
            guard adjusted != configuredTarget else { return }
            configuredTarget = adjusted
            if active == nil {
                updateStatus()
            } else {
                sendDriveTarget()
            }
            return
        }
        guard targets[key] != nil || key == 49, held.insert(key).inserted else { return }
        guard held.count == 1, targets[key] != nil else {
            stop()
            return
        }
        active = key
        sendDriveTarget()
    }

    override func keyUp(with event: NSEvent) {
        held.remove(event.keyCode)
        if active == event.keyCode { stop() }
    }

    func windowDidResignKey(_ notification: Notification) {
        stop()
        held.removeAll()
    }

    func windowWillClose(_ notification: Notification) {
        stop()
        NSApp.terminate(nil)
    }

    func receive(_ now: TimeInterval) {
        var bytes = [UInt8](repeating: 0, count: 8192)
        let count = Darwin.read(fd, &bytes, bytes.count)
        if count < 0 && (errno == EAGAIN || errno == EINTR) { return }
        guard count > 0 else { disconnect(); return }
        input.append(contentsOf: bytes.prefix(count))
        while let end = input.firstIndex(of: 10) {
            let line = String(decoding: input[..<end], as: UTF8.self)
                .trimmingCharacters(in: .newlines)
            input.removeSubrange(...end)
            if line == "OK \(mode.rawValue)" {
                ackDeadline = nil
            } else if line.hasPrefix("ERR ") {
                stop(line)
            } else if line.hasPrefix(">"), let separator = line.firstIndex(of: ":") {
                let field = line[line.index(after: line.startIndex)..<separator]
                let sample = (String(line[line.index(after: separator)...]), now)
                if field.hasSuffix("_control_rpm") {
                    measured[String(field.dropLast("_control_rpm".count))] = sample
                } else if field.hasSuffix("_pwm_pct") {
                    applied[String(field.dropLast("_pwm_pct".count))] = sample
                }
            }
        }
        if input.count > 8192 { input.removeAll() }
    }

    func wheelReadings(_ readings: [String: (String, TimeInterval)], now: TimeInterval) -> String {
        let values = wheels.map { wheel -> String in
            guard let (value, at) = readings[wheel], now - at < 1 else { return "–" }
            return value
        }
        return "앞(좌/우) \(values[0]) / \(values[1])    뒤(좌/우) \(values[2]) / \(values[3])"
    }

    func tick() {
        let now = ProcessInfo.processInfo.systemUptime
        if active != nil && configuredTarget > 0 && (now - lastTick >= 0.35 || now >= (ackDeadline ?? .infinity)) {
            stop("응답 지연으로 정지 · 키를 놓고 다시 누르세요")
        }
        lastTick = now
        receive(now)
        if active != nil && configuredTarget > 0 && now >= nextHold {
            send("HOLD")
            nextHold = now + holdInterval
        }
        speeds.stringValue = "실측 RPM   \(wheelReadings(measured, now: now))"
        outputs.stringValue = "적용 PWM%   \(wheelReadings(applied, now: now))"
        if now >= nextLog {
            let line = "\(status.stringValue)  |  \(targetSpeeds.stringValue)  |  \(outputs.stringValue)  |  \(speeds.stringValue)"
            if active != nil || line != previousLog {
                print(line)
                fflush(stdout)
                previousLog = line
            }
            nextLog = now + 0.5
        }
    }
}

guard CommandLine.arguments.count == 2, let port = Int32(CommandLine.arguments[1]) else { exit(2) }
signal(SIGPIPE, SIG_IGN)
let app = NSApplication.shared
app.setActivationPolicy(.regular)
let window = DriveWindow(port: port)
window.makeKeyAndOrderFront(nil)
app.activate(ignoringOtherApps: true)
let timer = Timer(timeInterval: 0.025, repeats: true) { _ in window.tick() }
RunLoop.main.add(timer, forMode: .common)
app.run()
