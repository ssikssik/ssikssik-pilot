import Foundation
import JetlinkRegistry

/// The integrated graph lives under its own digest. USB clients still consume
/// the unmodified Parallax row followed by 166 corrected lateral values.
final class NooV8 {
  static let key = "ssikssik_noo_v8"
  static let graph = "74830595ed4276e9b897b3a38bb214f93fa58e684e1d1ccd3ee47241813e8be9"
  static let integrated = "0e42a00ec008efcce119cbafecf3f4924102316671b2625ca919a4bf8f5ba030"
  // Keep cached r1 models out of ordinary camera sessions after upgrading.
  static let previous = "8481d32731445ff8e06e2190c3ceab00dae52e4d57557ca78e0c3c950a768e97"
  static let s2b = "7bd6da6408e755266b1d326aebbdefec6e7415dd5ca923777cda03cb3c9b16e5"
  static let s2bBytes: Int64 = 841148567
  static func isIntegrated(_ sha: String) -> Bool { sha == integrated || sha == previous || sha == s2b }
  static let bytes: Int64 = 840876760
  static let s2bKey = "ssikssik_noo_v8_s2b"
  let modelSHA: String
  let modelBytes: Int64

  init(useS2b: Bool = false) {
    modelSHA = useS2b ? Self.s2b : Self.integrated
    modelBytes = useS2b ? Self.s2bBytes : Self.bytes
  }

  static func verifiedS2b(runtime: String?, entry: CacheEntry) -> Bool {
    guard let name = marker(for: runtime) else { return false }
    let root = URL(fileURLWithPath: "/opt/ssikssik-noo-v8-s2b")
    let receipt = root.appending(path: name + ".json")
    func owned(_ url: URL, type: FileAttributeType) -> [FileAttributeKey: Any]? {
      guard let attrs = try? FileManager.default.attributesOfItem(atPath: url.path),
            attrs[.type] as? FileAttributeType == type,
            (attrs[.ownerAccountID] as? NSNumber)?.intValue == 0,
            let mode = attrs[.posixPermissions] as? NSNumber, mode.intValue & 0o022 == 0 else { return nil }
      return attrs
    }
    guard owned(root, type: .typeDirectory) != nil,
          let attrs = owned(receipt, type: .typeRegular), ((attrs[.size] as? NSNumber)?.intValue ?? 4096) < 4096,
          let data = try? Data(contentsOf: receipt),
          let recorded = (try? JSONSerialization.jsonObject(with: data)) as? [String: [UInt64]] else { return false }
    return [entry.path, entry.metaPath].allSatisfy { url in
      guard let attrs = owned(url, type: .typeRegular),
            let device = attrs[.systemNumber] as? NSNumber, let inode = attrs[.systemFileNumber] as? NSNumber,
            let size = attrs[.size] as? NSNumber, let date = attrs[.modificationDate] as? Date,
            date.timeIntervalSince1970 >= 0, date.timeIntervalSince1970 < 1e11 else { return false }
      return recorded[url.lastPathComponent] == [device.uint64Value, inode.uint64Value, size.uint64Value,
                                                UInt64(date.timeIntervalSince1970.rounded(.down))]
    }
  }

  static let stockBytes: Int64 = 766236295
  static func marker(for runtime: String?) -> String? {
    switch runtime {
    case "10.16.2.10": return "verified-version"
    case "11.4.1.31": return "verified-version-trt11"
    default: return nil
    }
  }
  static let stock = 22_040
  static let reply = stock + 166
  static let outputs = reply + 1 + 33
  static let packed = 64 * 4 + 65536

  static func accepts(_ flags: Wire.Flag, spec: ModelSpec) -> Bool {
    spec.sha256 == integrated && spec.nbytes == bytes && acceptsLayout(flags, spec: spec)
  }

  func acceptsFrame(_ flags: Wire.Flag, spec: ModelSpec) -> Bool {
    spec.sha256 == modelSHA && spec.nbytes == modelBytes && Self.acceptsLayout(flags, spec: spec)
  }

  static func acceptsProbe(spec: ModelSpec) -> Bool {
    let flags: Wire.Flag = [.nooV8, .wantHidden]
    return accepts(flags, spec: spec)
      || (spec.sha256 == s2b && spec.nbytes == s2bBytes && acceptsLayout(flags, spec: spec))
  }

  private static func acceptsLayout(_ flags: Wire.Flag, spec: ModelSpec) -> Bool {
    flags.contains([.nooV8, .wantHidden])
      && flags.subtracting([.resetQueues, .wantState, .wantHidden, .framePreloaded, .nooV8]).isEmpty
      && spec.frameSkip == 4
      && spec.input("new_img") == [2, 6, 128, 256] && spec.input("desire") == [8]
      && spec.input("traffic_convention") == [1, 2] && spec.input("action_t") == [1, 2]
      && spec.input("nav_map") == [1, 1, 256, 256] && spec.input("navigation") == [1, 47]
      && spec.packedCount == 59 && spec.output("outputs") == [1, outputs]
      && spec.hiddenRange == 2066..<18450
      && spec.outputSlices.contains(NamedSlice("noo_lateral", stock..<reply))
      && spec.outputSlices.contains(NamedSlice("noo_steer", reply..<(reply + 1)))
      && spec.outputSlices.contains(NamedSlice("noo_curb", (reply + 1)..<outputs))
      && ["map", "navigation"].allSatisfy {
        let name = "state_\($0)_features_q"
        return spec.input(name) == [128, 1, 64] && spec.output("next_" + name) == [128, 1, 64]
      }
  }

  static func wireSpec(_ spec: ModelSpec) -> ModelSpec {
    let extra = ["nav_map", "navigation", "state_map_features_q", "state_navigation_features_q"]
    return ModelSpec(
      sha256: graph, nbytes: stockBytes, frameSkip: spec.frameSkip,
      inputShapes: spec.inputShapes.filter { !extra.contains($0.name) },
      outputShapes: spec.outputShapes.filter { !["next_state_map_features_q", "next_state_navigation_features_q"].contains($0.name) }.map {
        $0.name == "outputs" ? NamedShape("outputs", [1, stock]) : $0
      },
      outputSlices: spec.outputSlices.filter { !$0.name.hasPrefix("noo_") && $0.name != "parallax_vision" }, checkpoint: spec.checkpoint)
  }

  static func verified(runtime: String?) -> Bool {
    guard let name = marker(for: runtime) else { return false }
    let root = "/opt/ssikssik-noo-v8"
    let marker = root + "/" + name
    for (path, type) in [(root, FileAttributeType.typeDirectory), (marker, .typeRegular)] {
      guard let attrs = try? FileManager.default.attributesOfItem(atPath: path),
            attrs[.type] as? FileAttributeType == type,
            (attrs[.ownerAccountID] as? NSNumber)?.intValue == 0,
            let mode = attrs[.posixPermissions] as? NSNumber, mode.intValue & 0o022 == 0 else { return false }
    }
    return (try? String(contentsOfFile: marker, encoding: .utf8)) == "3\n"
  }

  static func probePacked() -> [Float] {
    var inputs = [Float](repeating: 0, count: packed / 4)
    inputs[8...12] = [1, 0, 0.48, 0.375, 6]
    inputs[16] = 1
    inputs[27] = 1
    _ = inputs.withUnsafeMutableBytes { (bytes: UnsafeMutableRawBufferPointer) in
      bytes.baseAddress!.advanced(by: 256).initializeMemory(as: UInt8.self, repeating: 1, count: 65536)
    }
    return inputs
  }

  private var previous: UInt32?
  private var activeRoute: UInt64 = 0
  private var activeCommand = 0
  private var history: Float = 0
  private var steer = 0.0
  private var speed = 0.0
  private var scalars = [Float](repeating: 0, count: 59)

  /// Discard the route id and speed only from the GPU inputs. The CPU uses
  /// them for route transitions, slew limiting and the steering cap.
  func prepare(frame: UInt32, reset: Bool, packed: UnsafeRawPointer) -> Bool {
    if !reset {
      guard let previous, (1..<0x8000_0000).contains(frame &- previous) else { return false }
    }
    var route: UInt64 = 0
    var command = 0
    var nonzero = 0
    for i in 0..<64 {
      let value = packed.loadUnaligned(fromByteOffset: 4 * i, as: Float.self)
      guard value.isFinite else { return false }
      switch i {
      case 0..<12: scalars[i] = value
      case 12:
        guard value >= 0 else { return false }
        speed = Double(value)
      case 13..<17:
        guard let part = UInt16(exactly: value) else { return false }
        route = route << 16 | UInt64(part)
      default:
        scalars[i - 5] = value
        if i < 63 && value != 0 {
          nonzero += 1
          if value == 1 && (i == 27 || i == 32) { command = i - 17 }
        }
      }
    }
    let pixels = UnsafeRawBufferPointer(start: packed + 256, count: 65536)
    let hasMap = pixels.contains { $0 != 0 }
    guard route != 0 || !hasMap else { return false }
    if !hasMap || nonzero != 1 || command == 0 || !(0...1).contains(scalars[58]) {
      route = 0
      command = 0
    }
    if reset || activeRoute != route || activeCommand != command {
      history = 0
      steer = 0
    }
    activeRoute = route
    activeCommand = command
    previous = frame
    return true
  }

  func stage(_ loop: StateLoop, frame: UInt32, reset: Bool, warped: UnsafeRawPointer?, packed: UnsafeRawPointer) throws {
    guard prepare(frame: frame, reset: reset, packed: packed), loop.routeMap(packed + 256) else {
      throw HostError.failed("invalid NOO v8 frame")
    }
    try scalars.withUnsafeBytes { s in
      if let warped {
        try loop.stage(warped: warped, packed: s.baseAddress!)
      } else {
        try loop.stage(packed: s.baseAddress!)
      }
    }
  }

  /// numpy.gradient on the original non-uniform 33-point time grid.
  private static let times = (0...32).map { Double(10 * $0 * $0) / 1024 }
  private static func gradient(_ values: [Double]) -> [Double] {
    var slope = [Double](repeating: 0, count: 33)
    slope[0] = (values[1] - values[0]) / (times[1] - times[0])
    for i in 1..<32 {
      let a = times[i] - times[i - 1]
      let b = times[i + 1] - times[i]
      let left = -b / (a * (a + b)) * values[i - 1]
      let middle = (b - a) / (a * b) * values[i]
      slope[i] = left + middle + a / (b * (a + b)) * values[i + 1]
    }
    slope[32] = (values[32] - values[31]) / (times[32] - times[31])
    return slope
  }

  /// Match jetlink.noo_math.curb_adjust and direct_adjust. The original
  /// camera row (including its hidden features) must never be overwritten.
  func correct(_ row: UnsafeMutablePointer<Float>, until deadline: UInt64) -> Bool {
    guard DispatchTime.now().uptimeNanoseconds < deadline, Convert.allFinite(row, count: Self.outputs) else { return false }
    let lateral = row + Self.stock
    let dy = UnsafeBufferPointer(start: row + Self.reply + 1, count: 33)
    guard activeCommand == 10, dy.contains(where: { $0 != 0 }) else {
      history = 0
      steer = 0
      return true
    }
    guard dy.allSatisfy({ $0 >= -0.24001 && $0 <= 1e-6 }) else { return false }
    let left = max(row[66], row[74], row[536], row[544])
    // Plan row 1098 is the thirteenth future point's y (zero-based index 12).
    let room = max(0, -Double(left) - 1.20 + min(Double(lateral[12]), 0))
    let wanted = -Double(dy.min()!)
    let amount = min(room, min(Double(history) + 0.025, max(Double(history) - 0.025, wanted)))
    history = Float(amount)
    let scale = Float(amount / max(wanted, 1e-7))
    let delta = dy.map { Double($0 * scale) }
    if delta.contains(where: { $0 != 0 }) {
      let dx = Self.gradient((0...32).map { Double(row[917 + 15 * $0]) })
      let dY = Self.gradient((0...32).map { Double(lateral[$0]) })
      let slope = Self.gradient(delta)
      var yaw = [Double](repeating: 0, count: 33)
      for i in 1...32 {
        let denominator = dx[i] * dx[i] + dY[i] * (dY[i] + slope[i])
        yaw[i] = atan2(dx[i] * slope[i], max(1, denominator))
      }
      var rate = Self.gradient(yaw)
      rate[0] = 0
      for i in 0...32 {
        lateral[i] += Float(delta[i])
        lateral[99 + i] = Float(Double(lateral[99 + i]) + yaw[i])
        lateral[132 + i] = Float(Double(lateral[132 + i]) + rate[i])
      }
    }
    let base = Double(lateral[165])
    if speed > 2.5 && history > 0 && base > 0 {
      let space = -Double(left) - 1.20 + min(Double(lateral[12]), 0)
      let gain = max(0, min(1, Double(history) / 0.20, space / 0.20))
      let cap = min(0.16, 0.18 * base, 0.0025 * speed * speed)
      steer = min(steer + 0.02, gain * min(cap, max(0, base - Double(row[Self.reply]))))
      lateral[165] = Float(base - steer)
    } else {
      steer = 0
    }
    return Convert.allFinite(lateral, count: 166) && DispatchTime.now().uptimeNanoseconds < deadline
  }
}
