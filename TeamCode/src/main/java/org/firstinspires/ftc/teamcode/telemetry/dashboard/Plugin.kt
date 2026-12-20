package org.firstinspires.ftc.teamcode.telemetry.dashboard

import android.content.Context
import com.bylazar.panels.Panels
import com.bylazar.panels.plugins.BasePluginConfig
import com.bylazar.panels.server.Socket
import com.qualcomm.ftccommon.FtcEventLoop
import com.qualcomm.robotcore.eventloop.opmode.OpMode
import com.qualcomm.robotcore.eventloop.opmode.OpModeManagerImpl
import com.bylazar.panels.plugins.Plugin as PanelsPlugin

/** Plugin config. Enabled exactly when [LaptopDashboard.ENABLED] is true. */
open class DashboardPluginConfig : BasePluginConfig() {
    override var isEnabled: Boolean
        get() = LaptopDashboard.ENABLED
        set(_) {}
}

/**
 * The team's Panels plugin (backend half). Panels finds it because:
 *  - the APK has assets/web/plugins/<this package>/ (config.json + svelte.js, built by the
 *    gzipDashboardWeb task in TeamCode/build.gradle from src/main/dashboard-web/), and
 *  - this package has a Kotlin singleton named `Plugin` (Panels uses `objectInstance`, which is
 *    why this one class is Kotlin).
 *
 * It only moves messages. All logic is Java: [DashboardBridge] (feeds + commands),
 * [LaptopDashboard] (the on/off switch and the per-loop capture) and [RoutePlayerOpMode].
 */
object Plugin : PanelsPlugin<DashboardPluginConfig>(DashboardPluginConfig()) {

    override fun onRegister(panelsInstance: Panels, context: Context) {
        DashboardBridge.attach { type, data -> send(type, data) }
    }

    override fun onNewClient(client: Socket.ClientSocket) {
        // A new browser tab gets the latest value of every feed right away.
        for ((type, data) in DashboardBridge.snapshot()) {
            sendClient(client, type, data)
        }
    }

    override fun onMessage(client: Socket.ClientSocket, type: String, data: Any?) {
        DashboardBridge.onMessage(type, data?.toString())
    }

    override fun onAttachEventLoop(eventLoop: FtcEventLoop) {}
    override fun onOpModeManager(o: OpModeManagerImpl) {}
    override fun onOpModePreInit(opMode: OpMode) {}
    override fun onOpModePreStart(opMode: OpMode) {}
    override fun onOpModePostStop(opMode: OpMode) {}
    override fun onEnablePanels() {}
    override fun onDisablePanels() {}
}
