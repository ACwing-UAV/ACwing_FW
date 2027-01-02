package com.acwing.pilot;

import android.os.Bundle;
import com.getcapacitor.BridgeActivity;

public class MainActivity extends BridgeActivity {

    @Override
    public void onCreate(Bundle savedInstanceState) {
        registerPlugin(PcSocketPlugin.class);       // before the web view starts
        super.onCreate(savedInstanceState);
        FlightScreen.useCutout(getWindow());
        // no bridge: the phone has no web view, and Capacitor shows its own message
        if (getBridge() != null) FlightScreen.ownEdges(getBridge().getWebView());
    }

    /** Also after a dialog, a permission request or the notification shade: the bars may be back. */
    @Override
    public void onWindowFocusChanged(boolean hasFocus) {
        super.onWindowFocusChanged(hasFocus);
        if (hasFocus) FlightScreen.hideBars(getWindow());
    }
}
