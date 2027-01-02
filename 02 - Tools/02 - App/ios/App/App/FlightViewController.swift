import UIKit
import Capacitor

/// The page with the sticks. A swipe that starts at an edge goes to the page first: the control centre, the notifications
/// and the home gesture need a second swipe. The home indicator stays visible (dimmed): iOS ignores this request while
/// the indicator is hidden.
class FlightViewController: CAPBridgeViewController {
    override func capacitorDidLoad() {
        bridge?.registerPluginInstance(PcSocketPlugin())
    }

    override var preferredScreenEdgesDeferringSystemGestures: UIRectEdge { .all }
}
