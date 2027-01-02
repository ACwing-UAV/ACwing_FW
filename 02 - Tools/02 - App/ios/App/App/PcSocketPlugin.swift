import Capacitor
import Foundation
import Network

/// One TCP connection to the PC that gives orders (src/pc/socket.ts). It carries bytes and knows nothing of them.
/// The first time iOS asks the pilot for the local network (NSLocalNetworkUsageDescription).
@objc(PcSocketPlugin)
class PcSocketPlugin: CAPPlugin, CAPBridgedPlugin {
    let identifier = "PcSocketPlugin"
    let jsName = "PcSocket"
    let pluginMethods: [CAPPluginMethod] = [
        CAPPluginMethod(name: "open", returnType: CAPPluginReturnPromise),
        CAPPluginMethod(name: "write", returnType: CAPPluginReturnPromise),
        CAPPluginMethod(name: "close", returnType: CAPPluginReturnPromise)
    ]

    /// everything below happens here
    private let queue = DispatchQueue(label: "pc-socket")
    private var connection: NWConnection?

    @objc func open(_ call: CAPPluginCall) {
        guard let host = call.getString("host"), let number = call.getInt("port"), let raw = UInt16(exactly: number),
              let port = NWEndpoint.Port(rawValue: raw) else {
            call.reject("address")
            return
        }
        let id = call.getInt("id") ?? 0
        queue.async {
            self.connection?.cancel()
            let tcp = NWProtocolTCP.Options()
            tcp.noDelay = true
            let c = NWConnection(host: NWEndpoint.Host(host), port: port, using: NWParameters(tls: nil, tcp: tcp))
            self.connection = c
            var opened = false
            c.stateUpdateHandler = { [weak self, weak c] state in
                guard let self, let c else { return }
                switch state {
                case .ready:
                    opened = true
                    call.resolve()
                    self.read(c, id)
                case .failed, .cancelled:
                    if opened { self.notifyListeners("closed", data: ["id": id]) } else { call.reject("not connected") }
                    c.stateUpdateHandler = nil
                    c.cancel()
                default:
                    break       // .waiting: no way there yet, or the question is still open. The page has a time limit
                }
            }
            c.start(queue: self.queue)
        }
    }

    private func read(_ c: NWConnection, _ id: Int) {
        c.receive(minimumIncompleteLength: 1, maximumLength: 4096) { [weak self, weak c] data, _, end, error in
            guard let self, let c else { return }
            if let data, !data.isEmpty {
                self.notifyListeners("data", data: ["id": id, "data": data.base64EncodedString()])
            }
            if end || error != nil { c.cancel() } else { self.read(c, id) }
        }
    }

    @objc func write(_ call: CAPPluginCall) {
        let data = Data(base64Encoded: call.getString("data") ?? "")
        queue.async {
            guard let c = self.connection, let data else {
                call.reject("closed")
                return
            }
            c.send(content: data, completion: .contentProcessed { error in
                if error == nil { call.resolve() } else { call.reject("closed") }
            })
        }
    }

    @objc func close(_ call: CAPPluginCall) {
        queue.async {
            self.connection?.cancel()
            self.connection = nil
            call.resolve()
        }
    }
}
