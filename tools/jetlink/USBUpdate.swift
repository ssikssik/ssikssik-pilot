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
#endif
