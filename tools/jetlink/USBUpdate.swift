#if os(Linux) || os(macOS)
import Foundation

/// One short-lived helper per upgrade attempt. No daemon, socket or work on inference frames.
final class USBUpdate {
  private let process = Process()
  private let input = Pipe()
  private let output = Pipe()
  static let helper = "/opt/jetlink/current/bin/ssikssik_update.py"
  static var version: String? {
    guard FileManager.default.isReadableFile(atPath: helper) else { return nil }
    return try? String(contentsOfFile: "/opt/jetlink/current/VERSION", encoding: .utf8)
      .trimmingCharacters(in: .whitespacesAndNewlines)
  }

  init(longRunning: Bool) throws {
    process.executableURL = URL(fileURLWithPath: "/usr/bin/timeout")
    process.arguments = ["-k", "30", longRunning ? "2370" : "90", "/usr/bin/python3", "-I", "-u", Self.helper]
    process.standardInput = input
    process.standardOutput = output
    process.standardError = FileHandle.standardError
    try process.run()
  }

  deinit {
    try? input.fileHandleForWriting.close()
    try? output.fileHandleForReading.close()
  }

  func exchange(_ line: String) throws -> String {
    guard process.isRunning, line.utf8.count <= 100_000,
          !line.contains("\n"), !line.contains("\r") else { throw HostError.invalid("bad USB update packet") }
    try input.fileHandleForWriting.write(contentsOf: Data((line + "\n").utf8))
    var reply = Data()
    while reply.count < 100_000 {
      let bytes = output.fileHandleForReading.availableData
      guard !bytes.isEmpty else { break }
      reply.append(bytes)
      if reply.last == 10 { return String(decoding: reply.dropLast(), as: UTF8.self) }
    }
    throw HostError.failed("USB update helper stopped")
  }
}

/// JetPack 7.2.2 only: the upgrade leaves JetPack 7.2.1's TensorRT installed.
public enum OldTensorRT {
  /// The helper decides. Its own unit outlives a server restart and stays out of the way.
  public static func clean(cache: URL) {
    let bin = "/opt/jetlink/current/bin/"
    guard FileManager.default.fileExists(atPath: bin + "jetpack-7.2.2") else { return }
    let process = Process()
    process.executableURL = URL(fileURLWithPath: "/usr/bin/systemd-run")
    process.arguments = ["--quiet", "--collect", "--unit=ssikssik-trt-clean", "--property=Type=exec",
                         "--property=Nice=19", "--property=IOSchedulingClass=idle", "--property=KillMode=mixed",
                         "--property=TimeoutStopSec=10min", "--property=UMask=0022",
                         "/usr/bin/python3", "-I", "-B", "-u", bin + "ssikssik_jetpack.py", "clean", cache.path]
    try? process.run()
  }
}
#endif
