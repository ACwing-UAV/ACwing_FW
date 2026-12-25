package com.acwing.pilot;

import android.graphics.Rect;
import android.os.Build;
import android.view.View;
import android.view.Window;
import android.view.WindowManager;
import androidx.core.view.ViewCompat;
import androidx.core.view.WindowCompat;
import androidx.core.view.WindowInsetsCompat;
import androidx.core.view.WindowInsetsControllerCompat;
import java.util.Collections;

/** The whole screen for the sticks: no system bars, no back gesture under the thumbs. */
final class FlightScreen {

    private FlightScreen() {}

    /** A swipe from the top or the bottom shows the bars for a moment; they leave by themselves. */
    static void hideBars(Window window) {
        WindowInsetsControllerCompat bars = WindowCompat.getInsetsController(window, window.getDecorView());
        bars.setSystemBarsBehavior(WindowInsetsControllerCompat.BEHAVIOR_SHOW_TRANSIENT_BARS_BY_SWIPE);
        bars.hide(WindowInsetsCompat.Type.systemBars());
    }

    /** The page is drawn beside the notch too, and keeps its controls away from it (safe areas in styles.css). */
    static void useCutout(Window window) {
        if (Build.VERSION.SDK_INT < Build.VERSION_CODES.P) return;
        WindowManager.LayoutParams p = window.getAttributes();
        p.layoutInDisplayCutoutMode = WindowManager.LayoutParams.LAYOUT_IN_DISPLAY_CUTOUT_MODE_SHORT_EDGES;
        window.setAttributes(p);
    }

    /** Android 10 and later: a swipe from the left or right edge belongs to the page. The home gesture cannot be taken. */
    static void ownEdges(View page) {
        page.addOnLayoutChangeListener((v, left, top, right, bottom, oldLeft, oldTop, oldRight, oldBottom) ->
            ViewCompat.setSystemGestureExclusionRects(v, Collections.singletonList(new Rect(0, 0, right - left, bottom - top)))
        );
    }
}
