package com.acwing.pilot;

import android.content.Context;
import android.net.ConnectivityManager;
import android.net.LinkProperties;
import android.net.Network;
import android.net.RouteInfo;
import android.util.Base64;
import com.getcapacitor.JSObject;
import com.getcapacitor.Plugin;
import com.getcapacitor.PluginCall;
import com.getcapacitor.PluginMethod;
import com.getcapacitor.annotation.CapacitorPlugin;
import java.io.IOException;
import java.io.InputStream;
import java.net.InetAddress;
import java.net.InetSocketAddress;
import java.net.Socket;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;

/** One TCP connection to the PC that gives orders (src/pc/socket.ts). It carries bytes and knows nothing of them. */
@CapacitorPlugin(name = "PcSocket")
public class PcSocketPlugin extends Plugin {

    private static final int OPEN_MS = 10_000;

    /** the writes, in order, away from the thread of the page */
    private final ExecutorService writer = Executors.newSingleThreadExecutor();
    private volatile Socket socket;

    @PluginMethod
    public void open(PluginCall call) {
        final String host = call.getString("host");
        final int port = call.getInt("port", 0), id = call.getInt("id", 0);
        shut();
        final Socket s = new Socket();
        socket = s;
        new Thread(() -> {
            try {
                final InetAddress to = InetAddress.getByName(host);
                useTheNetworkOf(to, s);
                s.setTcpNoDelay(true);
                s.connect(new InetSocketAddress(to, port), OPEN_MS);
            } catch (IOException | IllegalArgumentException e) {
                close(s);
                call.reject("not connected");
                return;
            }
            call.resolve();
            read(s, id);
        }, "pc-socket").start();
    }

    /** A Wi-Fi without internet is not the one Android uses by itself: the PC is looked for on its own network. The hotspot
     *  of this phone is in no list, and needs nothing. */
    private void useTheNetworkOf(InetAddress to, Socket s) throws IOException {
        final ConnectivityManager m = (ConnectivityManager) getContext().getSystemService(Context.CONNECTIVITY_SERVICE);
        for (Network n : m.getAllNetworks()) {
            final LinkProperties p = m.getLinkProperties(n);
            if (p == null) continue;
            for (RouteInfo r : p.getRoutes()) {
                if (!r.isDefaultRoute() && r.matches(to)) {
                    n.bindSocket(s);
                    return;
                }
            }
        }
    }

    private void read(Socket s, int id) {
        final byte[] b = new byte[4096];
        try {
            final InputStream in = s.getInputStream();
            for (int n; (n = in.read(b)) >= 0; ) {
                if (n > 0) notifyListeners("data", new JSObject().put("id", id).put("data", Base64.encodeToString(b, 0, n, Base64.NO_WRAP)));
            }
        } catch (IOException e) {
            // broken: the same as closed
        }
        close(s);
        notifyListeners("closed", new JSObject().put("id", id));
    }

    @PluginMethod
    public void write(PluginCall call) {
        final Socket s = socket;
        final byte[] b = Base64.decode(call.getString("data", ""), Base64.NO_WRAP);
        writer.execute(() -> {
            try {
                if (s == null) throw new IOException();
                s.getOutputStream().write(b);
                call.resolve();
            } catch (IOException e) {
                call.reject("closed");
            }
        });
    }

    @PluginMethod
    public void close(PluginCall call) {
        shut();
        call.resolve();
    }

    private void shut() {
        final Socket s = socket;
        socket = null;
        if (s != null) close(s);
    }

    private static void close(Socket s) {
        try {
            s.close();
        } catch (IOException e) {
            // it was already
        }
    }

    @Override
    protected void handleOnDestroy() {
        shut();
        writer.shutdown();
    }
}
