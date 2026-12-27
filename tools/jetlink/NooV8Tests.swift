import Foundation
import Testing
@testable import JetlinkServer

extension N16Tests {
  @Test("Only integrated Springbok can return the legacy V3 camera contract")
  func nooV8Contract() throws {
    func graph(_ sha: String = NooV8.integrated, _ outputs: Int = 22_240, bytes: Int64 = NooV8.bytes) -> ModelSpec {
      var inputs = [NamedShape("new_img", [2, 6, 128, 256]), NamedShape("desire", [8]),
                    NamedShape("traffic_convention", [1, 2]), NamedShape("action_t", [1, 2]),
                    NamedShape("nav_map", [1, 1, 256, 256]), NamedShape("navigation", [1, 47])]
      var results = [NamedShape("outputs", [1, outputs])]
      for name in ["map", "navigation"] {
        inputs.append(NamedShape("state_\(name)_features_q", [128, 1, 64]))
        results.append(NamedShape("next_state_\(name)_features_q", [128, 1, 64]))
      }
      return ModelSpec(sha256: sha, nbytes: bytes, frameSkip: 4,
                       inputShapes: inputs, outputShapes: results,
                       outputSlices: [NamedSlice("hidden_state", 2066..<18450), NamedSlice("parallax_vision", 18452..<22040),
                                      NamedSlice("noo_lateral", 22040..<22206),
                                      NamedSlice("noo_steer", 22206..<22207), NamedSlice("noo_curb", 22207..<22240)], checkpoint: nil)
    }
    let request: Wire.Flag = [.wantHidden, .nooV8]
    #expect(request.rawValue == 68)
    #expect(NooV8.integrated == "0e42a00ec008efcce119cbafecf3f4924102316671b2625ca919a4bf8f5ba030")
    #expect(!NooV8.accepts(request, spec: graph("8481d32731445ff8e06e2190c3ceab00dae52e4d57557ca78e0c3c950a768e97")))
    #expect(NooV8.isIntegrated(NooV8.previous))
    #expect(NooV8.isIntegrated(NooV8.integrated))
    #expect(!NooV8.isIntegrated(NooV8.graph))
    let s2b = graph(NooV8.s2b, bytes: NooV8.s2bBytes)
    #expect(NooV8.isIntegrated(NooV8.s2b))
    #expect(NooV8.acceptsProbe(spec: s2b))
    #expect(!NooV8.accepts(request, spec: s2b))
    #expect(NooV8(useS2b: true).acceptsFrame(request, spec: s2b))
    #expect(!NooV8(useS2b: true).acceptsFrame(.wantHidden, spec: s2b))
    #expect(!NooV8().acceptsFrame(request, spec: s2b))
    #expect(!NooV8.acceptsProbe(spec: graph(NooV8.s2b)))
    #expect(!NooV8.acceptsProbe(spec: graph(NooV8.s2b, 22_040, bytes: NooV8.s2bBytes)))
    #expect(NooV8.accepts(request, spec: graph()))
    #expect(NooV8.accepts([request, .framePreloaded, .wantState, .resetQueues], spec: graph()))
    #expect(!NooV8.accepts(.wantHidden, spec: graph()))
    #expect(!NooV8.accepts(.nooV8, spec: graph()))
    #expect(!NooV8.accepts([request, .navMap], spec: graph()))
    #expect(!NooV8.accepts([request, .reuseMap], spec: graph()))
    #expect(!NooV8.accepts(request, spec: graph(NooV8.graph)))
    #expect(!NooV8.accepts(request, spec: graph(NooV8.integrated, 22_040)))
    #expect(!NooV8.accepts(request, spec: graph().withFrameSkip(2)))
    let wire = try ModelSpec.from(NooV8.wireSpec(graph()).dictionary())
    #expect(wire.packedBytes == 48 && wire.nbytes == 766236295)
    #expect(wire.sha256 == NooV8.graph && wire.outputCount == 22040)
    #expect(wire.inputShapes.count == 4 && wire.outputShapes.count == 1)
    #expect(wire.outputSlices.count == 1)
    #expect(NooV8.packed == 64 * 4 + 65536)
    #expect(NooV8.marker(for: "10.16.2.10") == "verified-version")
    #expect(NooV8.marker(for: "11.4.1.31") == "verified-version-trt11")
    #expect(NooV8.marker(for: "11.4.1.30") == nil)
    #expect(NooV8.marker(for: nil) == nil)

    let engine = StagingEngine(graph().inputShapes.map { TensorSpec(name: $0.name, type: .float, shape: $0.shape) })
    let loop = try StateLoop(spec: graph(), engine: engine)
    let session = NooV8()
    let controls = NooV8.probePacked()
    try controls.withUnsafeBytes {
      try session.stage(loop, frame: 1, reset: true, warped: nil, packed: $0.baseAddress!)
    }
    let map = try #require(engine.hostInput("nav_map"))
    let nav = try #require(engine.hostInput("navigation"))
    let action = try #require(engine.hostInput("action_t"))
    #expect(map.load(as: Float.self) == 1 && map.load(fromByteOffset: 65535 * 4, as: Float.self) == 1)
    #expect(nav.load(as: Float.self) == 0 && nav.load(fromByteOffset: 10 * 4, as: Float.self) == 1)
    #expect(action.load(as: Float.self) == 0.48 && action.load(fromByteOffset: 4, as: Float.self) == 0.375)
  }

  @Test("Integrated output follows the Python curb and steering correction, preserving camera values")
  func nooV8Correction() throws {
    var controls = NooV8.probePacked()
    controls[12] = 8
    let session = NooV8()
    var model = [Float](repeating: 0, count: NooV8.outputs)
    for i in [66, 74, 536, 544] { model[i] = -2 }
    model[NooV8.reply - 1] = 1
    for i in 0...32 {
      model[917 + i * 15] = Float(i)
      model[NooV8.reply + 1 + i] = -Float(i) / 160
    }
    func sample(_ frame: UInt32, reset: Bool = false) throws -> [Float] {
      let ok = controls.withUnsafeBytes { session.prepare(frame: frame, reset: reset, packed: $0.baseAddress!) }
      try #require(ok)
      var row = model
      let valid = session.correct(&row, until: .max)
      try #require(valid)
      #expect(row.prefix(NooV8.stock) == model.prefix(NooV8.stock))
      return Array(row[NooV8.stock..<NooV8.reply])
    }
    let first = try sample(0, reset: true)
    #expect(abs(first[32] + 0.025) < 1e-6)
    #expect(abs(first[100] + 0.00078124984) < 1e-7)
    #expect(abs(first[133] + 0.059999987) < 1e-6)
    #expect(abs(first[165] - 0.98) < 1e-6)
    for i: UInt32 in 1...6 { _ = try sample(i) }
    let limited = try sample(7)
    #expect(abs(limited[133] + 0.47999376) < 1e-6)
    #expect(abs(limited[165] - 0.84) < 1e-6)
    controls[16] = 2
    let changed = try sample(8)
    #expect(changed == first)
    model[74] = -1
    let blocked = try sample(9)
    #expect(blocked[32] == 0 && blocked[165] == 1)
    model[74] = -2
    controls[27] = 0
    controls[32] = 1
    let left = try sample(10)
    #expect(left == blocked)
  }

  @Test("Integrated NOO rejects stale or malformed inputs, invalid predictions and missed deadlines")
  func nooV8Rejects() {
    var controls = NooV8.probePacked()
    let session = NooV8()
    func accept(_ frame: UInt32, _ reset: Bool = false) -> Bool {
      controls.withUnsafeBytes { session.prepare(frame: frame, reset: reset, packed: $0.baseAddress!) }
    }
    #expect(!accept(0))
    #expect(accept(UInt32.max, true))
    #expect(accept(0))
    #expect(!accept(0))
    #expect(!accept(UInt32.max))
    controls[16] = 0
    #expect(!accept(1))
    controls[16] = 1.1
    #expect(!accept(1))
    controls[16] = 1
    controls[12] = -.infinity
    #expect(!accept(1))
    controls[12] = 8
    #expect(accept(1))
    var row = [Float](repeating: 0, count: NooV8.outputs)
    let expired = session.correct(&row, until: 0)
    #expect(!expired)
    for value: Float in [-0.25, 0.001, .nan, .infinity] {
      row[NooV8.reply + 1] = value
      let accepted = session.correct(&row, until: .max)
      #expect(!accepted)
    }
  }
}
