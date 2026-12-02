package edu.ncsu.ece306.controller

import androidx.lifecycle.ViewModel
import androidx.lifecycle.viewModelScope
import kotlinx.coroutines.Job
import kotlinx.coroutines.channels.Channel
import kotlinx.coroutines.delay
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow
import kotlinx.coroutines.flow.update
import kotlinx.coroutines.isActive
import kotlinx.coroutines.launch
import kotlinx.coroutines.withTimeoutOrNull
import java.util.Locale
import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.cos
import kotlin.math.hypot
import kotlin.math.roundToInt
import kotlin.math.sin

enum class ConnectionStatus {
    DISCONNECTED,
    CONNECTING,
    CONNECTED,
}

enum class TelemetryViewMode {
    MAP_2D,
    RAW_LOG,
}

data class WallDot(val xCm: Float, val yCm: Float)

object RoverMapMath {
    // Front bumper (ToF zero plane) sits ~8 cm ahead of the wheel-axle pivot center
    const val TOF_PIVOT_OFFSET_CM = 8.0f

    fun normalizeDeg(deg: Int): Int = ((deg % 360) + 360) % 360

    fun displayHeadingDeg(rawDeg: Int, baseHeadingDeg: Int?, relativeUp: Boolean): Int {
        return if (relativeUp && baseHeadingDeg != null) {
            normalizeDeg(rawDeg - baseHeadingDeg)
        } else {
            normalizeDeg(rawDeg)
        }
    }

    fun rotateForDisplay(
        xCm: Float,
        yCm: Float,
        baseHeadingDeg: Int?,
        relativeUp: Boolean,
    ): Pair<Float, Float> {
        if (!relativeUp || baseHeadingDeg == null) return xCm to yCm
        val rad = baseHeadingDeg * PI / 180.0
        val c = cos(rad).toFloat()
        val s = sin(rad).toFloat()
        return (xCm * c - yCm * s) to (xCm * s + yCm * c)
    }

    fun projectWallCm(xCm: Int, yCm: Int, angleDeg: Int, tofMm: Int): WallDot? {
        if (angleDeg < 0 || tofMm !in 15..1950) return null
        val rad = angleDeg * PI / 180.0
        val distCm = tofMm / 10f + TOF_PIVOT_OFFSET_CM
        return WallDot(
            xCm = xCm + (sin(rad) * distCm).toFloat(),
            yCm = yCm + (cos(rad) * distCm).toFloat(),
        )
    }

    fun quantizeArcadeStick(nxRaw: Float, nyRaw: Float): Pair<Int, Int> {
        val mag = hypot(nxRaw, nyRaw)
        if (mag < 0.14f) return 0 to 0

        // Clamp radially inside unit circle before axis shaping
        val scale = if (mag > 1f) 1f / mag else 1f
        val nx = nxRaw * scale
        val ny = nyRaw * scale
        val ax = abs(nx)
        val ay = abs(ny)

        fun mapLevel(v: Float, dead: Float): Int {
            val frac = ((v - dead) / (1f - dead)).coerceIn(0f, 1f)
            return (1 + (frac * 3.99f).toInt()).coerceIn(1, 4)
        }

        // Anti-accidental-spin zone: near vertical stays pure straight-lock forward/back
        val steer = if (ay >= 0.16f && ax < 0.16f) {
            0
        } else if (ax < 0.16f) {
            0
        } else {
            val lvl = mapLevel(ax, 0.16f)
            if (nx > 0f) lvl else -lvl
        }

        // Only engage pure in-place spin when nearly horizontal AND pulled out past spin gate
        val thr = if (ay < 0.18f && ax >= 0.18f) {
            0
        } else if (ay < 0.16f) {
            0
        } else {
            val lvl = mapLevel(ay, 0.16f)
            if (ny > 0f) lvl else -lvl
        }

        return thr to steer
    }
}

data class ControllerUiState(
    val ip: String = "",
    val port: Int = 8181,
    val ssid: String = "--",
    val battery: String = "--",
    val status: ConnectionStatus = ConnectionStatus.DISCONNECTED,
    val ntfyStatus: String = "Fetching IP from ntfy.sh...",
    val controlTab: Int = 0,          // 0 = Arcade RC, 1 = Precision, 2 = Proj 10
    val speedTier: Int = 1,           // 0 = Slow, 1 = Med, 2 = Fast
    val selectedTurnDeg: Int = 90,
    val selectedDistCm: Int = 25,
    val arcadeThr: Int = 0,           // -4..+4
    val arcadeSteer: Int = 0,         // -4..+4
    val angleDeg: Int? = null,
    val baseHeadingDeg: Int? = null,
    val headingUpRelative: Boolean = true,
    val tofMm: Int? = null,
    val odomXCm: Int = 0,
    val odomYCm: Int = 0,
    val isMoving: Boolean = false,
    val isStuck: Boolean = false,
    val arrivedPad: Int = 0,
    val nextPad: Int = 1,
    val tofGuardEnabled: Boolean = true,
    val tofStopMm: Int = 130,
    val irCalibrated: Boolean = false,
    val irLeft: Int? = null,
    val irRight: Int? = null,
    val blStage: Int = 0,
    val blLaps: Int = 0,
    val courseSecs: Int = 0,
    val pad8TimerSec: Int? = null,
    val blApproachSide: Int = 1,      // 0 = Straight, 1 = Left, 2 = Right
    val blApproachDeg: Int = 90,
    val blLineTurnDir: Int = 1,       // 0 = Auto, 1 = Right (CW), 2 = Left (CCW)
    val blBlankMode: Int = 1,         // 0 = Lab 0cm, 1 = Pad8 35cm, 2 = Far 50cm
    val showBlOverlay: Boolean = true,
    val viewMode: TelemetryViewMode = TelemetryViewMode.MAP_2D,
    val mapPoints: List<MapPoint> = emptyList(),
    val wallDots: List<WallDot> = emptyList(),
    val logs: List<String> = emptyList(),
    val errorBanner: String? = null,
)

class ControllerViewModel : ViewModel() {
    private val tcp = CarTcpClient()
    private val _ui = MutableStateFlow(ControllerUiState())
    val ui: StateFlow<ControllerUiState> = _ui.asStateFlow()

    private var holdJob: Job? = null
    private var pad8TimerJob: Job? = null
    private var lastAnnouncementId: String = ""

    @Volatile
    private var activeArcadeCmd: String? = null
    @Volatile
    private var arcadeEpoch: Long = 0L
    private val arcadeWake = Channel<Unit>(Channel.CONFLATED)

    companion object {
        private const val PIN = "1234"
        private const val HOLD_REFRESH_MS = 140L // Refresh well inside 800ms firmware lease
        private const val MIN_ARCADE_SEND_GAP_MS = 75L
        private const val MAX_LOGS = 200
        private const val MAX_POINTS = 1500
        private const val MAX_WALL_DOTS = 600
    }

    init {
        refreshFromNtfy()
        startNtfyStream()
    }

    fun updateIp(newIp: String) {
        _ui.update { it.copy(ip = newIp, errorBanner = null) }
    }

    fun setControlTab(tab: Int) {
        if (tab != 0) stopArcade(sendStop = true)
        _ui.update { it.copy(controlTab = tab.coerceIn(0, 2)) }
    }

    fun setSpeedTier(tier: Int) {
        val clamped = tier.coerceIn(0, 2)
        _ui.update { it.copy(speedTier = clamped) }
        val st = _ui.value
        if (st.arcadeThr != 0 || st.arcadeSteer != 0) {
            updateArcadeVector(st.arcadeThr, st.arcadeSteer)
        }
    }

    fun selectTurnAngle(deg: Int) {
        _ui.update { it.copy(selectedTurnDeg = deg.coerceIn(1, 360)) }
    }

    fun adjustTurnAngle(delta: Int) {
        val next = (_ui.value.selectedTurnDeg + delta).coerceIn(5, 360)
        _ui.update { it.copy(selectedTurnDeg = next) }
    }

    fun selectDistCm(cm: Int) {
        _ui.update { it.copy(selectedDistCm = cm.coerceIn(1, 500)) }
    }

    fun setViewMode(mode: TelemetryViewMode) {
        _ui.update { it.copy(viewMode = mode, showBlOverlay = false) }
    }

    fun showBlStatusOverlay() {
        _ui.update { it.copy(showBlOverlay = true) }
    }

    fun clearTelemetry() {
        _ui.update { it.copy(mapPoints = emptyList(), wallDots = emptyList(), logs = emptyList()) }
    }

    fun toggleMapHeadingMode() {
        _ui.update { it.copy(headingUpRelative = !it.headingUpRelative) }
    }

    fun zeroMap() {
        _ui.update { state ->
            state.copy(
                mapPoints = emptyList(),
                wallDots = emptyList(),
                odomXCm = 0,
                odomYCm = 0,
                baseHeadingDeg = state.angleDeg,
                isStuck = false,
            )
        }
        if (_ui.value.status == ConnectionStatus.CONNECTED) {
            sendImmediate("^${PIN}Z0000")
        }
    }

    fun refreshFromNtfy() {
        viewModelScope.launch {
            _ui.update { it.copy(ntfyStatus = "Polling ntfy.sh...", errorBanner = null) }
            val result = NtfyClient.fetchLatest()
            result.onSuccess { msg ->
                if (msg != null) {
                    applyAnnouncement(msg, fromLiveStream = false)
                } else {
                    _ui.update { it.copy(ntfyStatus = "No car IP posted in last 12h") }
                }
            }.onFailure { err ->
                _ui.update { it.copy(ntfyStatus = "ntfy fetch error: ${err.message ?: err.javaClass.simpleName}") }
            }
        }
    }

    private fun startNtfyStream() {
        viewModelScope.launch {
            NtfyClient.streamLive(
                onAnnouncement = { msg -> applyAnnouncement(msg, fromLiveStream = true) },
                onStatus = { status ->
                    _ui.update { it.copy(ntfyStatus = status) }
                },
            )
        }
    }

    private fun applyAnnouncement(msg: NtfyAnnouncement, fromLiveStream: Boolean) {
        val isNewId = msg.id.isNotEmpty() && msg.id != lastAnnouncementId
        if (isNewId) {
            lastAnnouncementId = msg.id
            appendLog("[ntfy] ${msg.rawMessage}")
        }
        val previousIp = _ui.value.ip.trim()
        val ipChanged = previousIp.isNotEmpty() && previousIp != msg.ip
        _ui.update { state ->
            state.copy(
                ip = msg.ip,
                port = msg.port,
                ssid = msg.ssid,
                battery = msg.battery,
                ntfyStatus = if (fromLiveStream) "Live IP update received" else "Ready (${msg.ssid})",
                errorBanner = if (ipChanged && state.status == ConnectionStatus.CONNECTED) {
                    "Car rebooted on new IP ${msg.ip} — tap Reconnect"
                } else {
                    null
                },
            )
        }
    }

    fun toggleConnection() {
        when (_ui.value.status) {
            ConnectionStatus.DISCONNECTED -> connectToCar()
            ConnectionStatus.CONNECTING, ConnectionStatus.CONNECTED -> disconnectFromCar()
        }
    }

    private fun connectToCar() {
        val targetIp = _ui.value.ip.trim()
        val targetPort = _ui.value.port
        if (targetIp.isEmpty()) {
            _ui.update { it.copy(errorBanner = "Enter or fetch car IP first") }
            return
        }
        _ui.update { it.copy(status = ConnectionStatus.CONNECTING, errorBanner = null) }
        appendLog("[TCP] Connecting to $targetIp:$targetPort ...")

        viewModelScope.launch {
            val res = tcp.connect(
                ip = targetIp,
                port = targetPort,
                scope = viewModelScope,
                onLine = { line ->
                    if (!line.startsWith("#MAP,")) {
                        appendLog("< $line")
                    }
                },
                onMapPoint = { pt ->
                    _ui.update { state ->
                        val next = (state.mapPoints + pt).takeLast(MAX_POINTS)
                        state.copy(mapPoints = next)
                    }
                },
                onTelemetry = { tel -> handleTelemetry(tel) },
                onDisconnected = { reason ->
                    arcadeEpoch++
                    holdJob?.cancel()
                    holdJob = null
                    activeArcadeCmd = null
                    _ui.update {
                        it.copy(
                            status = ConnectionStatus.DISCONNECTED,
                            arcadeThr = 0,
                            arcadeSteer = 0,
                            isMoving = false,
                            errorBanner = reason?.let { r -> "TCP closed: $r" },
                        )
                    }
                    appendLog("[TCP] Disconnected${reason?.let { " ($it)" } ?: ""}")
                },
            )
            res.onSuccess {
                _ui.update { it.copy(status = ConnectionStatus.CONNECTED, errorBanner = null) }
                appendLog("[TCP] Connected to $targetIp:$targetPort")
                tcp.sendCommand("^${PIN}?0000")
            }.onFailure { e ->
                _ui.update {
                    it.copy(
                        status = ConnectionStatus.DISCONNECTED,
                        errorBanner = "Connect failed: ${e.message ?: e.javaClass.simpleName}",
                    )
                }
                appendLog("[TCP] Failed: ${e.message ?: e.javaClass.simpleName}")
            }
        }
    }

    private fun handleTelemetry(tel: CarTelemetry) {
        val vbatFmt = if (tel.vbatCentivolts > 0) {
            val whole = tel.vbatCentivolts / 100
            val frac = tel.vbatCentivolts % 100
            String.format(Locale.US, "%d.%02dV", whole, frac)
        } else null

        if (tel.isBlActive) {
            if (holdJob?.isActive == true || activeArcadeCmd != null) {
                stopArcade(sendStop = false)
            }
            if (pad8TimerJob?.isActive == true) {
                pad8TimerJob?.cancel()
                pad8TimerJob = null
            }
        }

        _ui.update { state ->
            val hdg = if (tel.angleDeg >= 0) tel.angleDeg else (state.angleDeg ?: 0)
            val prev = state.mapPoints.lastOrNull()
            val hdgDelta = prev?.let {
                val d = abs(hdg - it.headingDeg)
                if (d > 180) 360 - d else d
            } ?: 360
            val shouldAppendPoint = prev == null || prev.xCm != tel.xCm || prev.yCm != tel.yCm ||
                hdgDelta >= 2 || prev.event != tel.flags
            val nextPoints = if (shouldAppendPoint) {
                (state.mapPoints + MapPoint(0, tel.xCm, tel.yCm, hdg, tel.flags)).takeLast(MAX_POINTS)
            } else {
                state.mapPoints
            }

            val projectedWall = RoverMapMath.projectWallCm(tel.xCm, tel.yCm, tel.angleDeg, tel.tofMm)
            val nextWalls = if (projectedWall != null) {
                val duplicate = state.wallDots.any {
                    hypot(it.xCm - projectedWall.xCm, it.yCm - projectedWall.yCm) < 3.0f
                }
                if (!duplicate) {
                    (state.wallDots + projectedWall).takeLast(MAX_WALL_DOTS)
                } else {
                    state.wallDots
                }
            } else {
                state.wallDots
            }

            val enteredBl = state.blStage == 0 && tel.blStage in 1..7
            val nextPadCalc = when {
                tel.arrivedPad in 1..7 -> tel.arrivedPad + 1
                tel.arrivedPad == 8 -> 8
                else -> state.nextPad
            }

            state.copy(
                angleDeg = if (tel.angleDeg >= 0) tel.angleDeg else state.angleDeg,
                baseHeadingDeg = state.baseHeadingDeg ?: (if (tel.angleDeg >= 0) tel.angleDeg else null),
                tofMm = tel.tofMm,
                battery = vbatFmt ?: state.battery,
                odomXCm = tel.xCm,
                odomYCm = tel.yCm,
                isMoving = tel.isMoving,
                isStuck = tel.isStuck,
                tofGuardEnabled = tel.tofGuardEnabled,
                tofStopMm = tel.tofStopMm ?: state.tofStopMm,
                irCalibrated = tel.irCalibrated,
                irLeft = tel.irLeft ?: state.irLeft,
                irRight = tel.irRight ?: state.irRight,
                blStage = tel.blStage,
                blLaps = tel.blLaps,
                courseSecs = tel.courseSecs,
                arrivedPad = tel.arrivedPad,
                nextPad = nextPadCalc,
                pad8TimerSec = if (tel.isBlActive) null else state.pad8TimerSec,
                showBlOverlay = if (enteredBl) true else state.showBlOverlay,
                mapPoints = nextPoints,
                wallDots = nextWalls,
            )
        }
    }

    private fun disconnectFromCar() {
        stopArcade(sendStop = true)
        pad8TimerJob?.cancel()
        pad8TimerJob = null
        tcp.disconnect()
        _ui.update {
            it.copy(
                status = ConnectionStatus.DISCONNECTED,
                arcadeThr = 0,
                arcadeSteer = 0,
                isMoving = false,
                pad8TimerSec = null,
            )
        }
    }

    fun updateArcadeVector(thrStep: Int, steerStep: Int) {
        if (_ui.value.status != ConnectionStatus.CONNECTED) return
        val thr = thrStep.coerceIn(-4, 4)
        val steer = steerStep.coerceIn(-4, 4)
        if (thr == 0 && steer == 0) {
            stopArcade(sendStop = true)
            return
        }

        val sChar = ('5'.code + thr).toChar()
        val tChar = ('5'.code + steer).toChar()
        val tierChar = ('0'.code + _ui.value.speedTier.coerceIn(0, 2)).toChar()
        val cmd = "^${PIN}G$sChar$tChar${tierChar}0"

        val changed = cmd != activeArcadeCmd
        activeArcadeCmd = cmd
        _ui.update { it.copy(arcadeThr = thr, arcadeSteer = steer, isStuck = false) }

        if (holdJob?.isActive != true) {
            val jobEpoch = ++arcadeEpoch
            appendLog("> $cmd (arcade)")
            holdJob = viewModelScope.launch {
                var lastSentCmd = ""
                var lastSentAtMs = 0L
                while (isActive &&
                    _ui.value.status == ConnectionStatus.CONNECTED &&
                    arcadeEpoch == jobEpoch
                ) {
                    val wire = activeArcadeCmd ?: break
                    val now = android.os.SystemClock.elapsedRealtime()
                    val elapsed = now - lastSentAtMs
                    if (wire != lastSentCmd && elapsed < MIN_ARCADE_SEND_GAP_MS) {
                        delay(MIN_ARCADE_SEND_GAP_MS - elapsed)
                    }
                    if (arcadeEpoch != jobEpoch) break
                    val finalWire = activeArcadeCmd ?: break
                    val ok = tcp.sendCommandIf(finalWire) {
                        arcadeEpoch == jobEpoch && activeArcadeCmd != null
                    }
                    if (!ok) break
                    lastSentCmd = finalWire
                    lastSentAtMs = android.os.SystemClock.elapsedRealtime()
                    withTimeoutOrNull(HOLD_REFRESH_MS) { arcadeWake.receive() }
                }
            }
        } else if (changed) {
            arcadeWake.trySend(Unit)
        }
    }

    fun stopArcade(sendStop: Boolean = true) {
        val wasActive = activeArcadeCmd != null || holdJob?.isActive == true
        arcadeEpoch++
        holdJob?.cancel()
        holdJob = null
        activeArcadeCmd = null
        _ui.update { it.copy(arcadeThr = 0, arcadeSteer = 0) }
        if (sendStop && wasActive && _ui.value.status == ConnectionStatus.CONNECTED) {
            sendImmediate("^${PIN}S0000")
        }
    }

    fun sendTurn(dir: Char) {
        if (_ui.value.status != ConnectionStatus.CONNECTED) return
        stopArcade(sendStop = false)
        val upper = dir.uppercaseChar()
        val deg = _ui.value.selectedTurnDeg.coerceIn(1, 360)
        val cmd = "^$PIN$upper%04d".format(deg)
        sendImmediate(cmd)
    }

    fun sendDriveCm(cm: Int = _ui.value.selectedDistCm) {
        if (_ui.value.status != ConnectionStatus.CONNECTED) return
        stopArcade(sendStop = false)
        val clamped = cm.coerceIn(1, 500)
        val cmd = "^${PIN}D%04d".format(clamped)
        _ui.update { it.copy(isStuck = false) }
        sendImmediate(cmd)
    }

    fun sendProbeTelemetry() {
        if (_ui.value.status != ConnectionStatus.CONNECTED) return
        sendImmediate("^${PIN}?0000")
    }

    fun sendStop() {
        arcadeEpoch++
        holdJob?.cancel()
        holdJob = null
        activeArcadeCmd = null
        _ui.update { it.copy(arcadeThr = 0, arcadeSteer = 0) }
        if (_ui.value.status == ConnectionStatus.CONNECTED) {
            sendImmediate("^${PIN}S0000")
        }
    }

    fun sendCalibrate() {
        arcadeEpoch++
        holdJob?.cancel()
        holdJob = null
        activeArcadeCmd = null
        _ui.update { it.copy(arcadeThr = 0, arcadeSteer = 0) }
        if (_ui.value.status == ConnectionStatus.CONNECTED) {
            sendImmediate("^${PIN}C0000")
        }
    }

    fun sendArrivedPad(pad: Int) {
        if (_ui.value.status != ConnectionStatus.CONNECTED) return
        if (_ui.value.blStage in 1..6) return
        stopArcade(sendStop = false)
        val p = pad.coerceIn(0, 8)
        _ui.update { state ->
            state.copy(
                arrivedPad = p,
                nextPad = when {
                    p in 1..7 -> p + 1
                    p == 8 -> 8
                    else -> state.nextPad
                },
            )
        }
        sendImmediate("^${PIN}P%04d".format(Locale.US, p))
    }

    fun sendClearPad() {
        if (_ui.value.status != ConnectionStatus.CONNECTED || _ui.value.blStage in 1..6) return
        _ui.update { it.copy(arrivedPad = 0) }
        sendImmediate("^${PIN}P0000")
    }

    fun toggleTofGuard() {
        if (_ui.value.status != ConnectionStatus.CONNECTED) return
        val next = !_ui.value.tofGuardEnabled
        _ui.update { it.copy(tofGuardEnabled = next) }
        sendImmediate("^${PIN}T%04d".format(Locale.US, if (next) 1 else 0))
    }

    fun sendCalibrateTofStop() {
        if (_ui.value.status != ConnectionStatus.CONNECTED || _ui.value.blStage in 1..6) return
        stopArcade(sendStop = false)
        _ui.update { it.copy(tofGuardEnabled = true, isStuck = false) }
        sendImmediate("^${PIN}T0002")
    }

    fun sendResetTofStop() {
        if (_ui.value.status != ConnectionStatus.CONNECTED || _ui.value.blStage in 1..6) return
        stopArcade(sendStop = false)
        _ui.update { it.copy(tofGuardEnabled = true, tofStopMm = 130) }
        sendImmediate("^${PIN}T0003")
    }

    fun sendIrCalStep(step: Int) {
        if (_ui.value.status != ConnectionStatus.CONNECTED || _ui.value.blStage in 1..6) return
        stopArcade(sendStop = false)
        val s = step.coerceIn(0, 4)
        sendImmediate("^${PIN}K%04d".format(Locale.US, s))
    }

    fun togglePad8Timer() {
        if (pad8TimerJob?.isActive == true) {
            pad8TimerJob?.cancel()
            pad8TimerJob = null
            _ui.update { it.copy(pad8TimerSec = null) }
            return
        }
        pad8TimerJob = viewModelScope.launch {
            for (sec in 45 downTo 0) {
                _ui.update { it.copy(pad8TimerSec = sec) }
                if (sec == 0) break
                delay(1000L)
            }
        }
    }

    fun setBlApproachSide(side: Int) {
        _ui.update { it.copy(blApproachSide = side.coerceIn(0, 2)) }
    }

    fun setBlApproachDeg(deg: Int) {
        _ui.update { it.copy(blApproachDeg = deg.coerceIn(0, 90)) }
    }

    fun setBlLineTurnDir(dir: Int) {
        _ui.update { it.copy(blLineTurnDir = dir.coerceIn(0, 2)) }
    }

    fun setBlBlankMode(mode: Int) {
        _ui.update { it.copy(blBlankMode = mode.coerceIn(0, 2)) }
    }

    fun buildBlInterceptCommand(st: ControllerUiState = _ui.value): String {
        val magDeg = if (st.blApproachSide == 0) 0 else st.blApproachDeg.coerceIn(0, 90)
        val d0 = when (st.blApproachSide) {
            0 -> when (st.blLineTurnDir) {
                1 -> '3'
                2 -> '4'
                else -> '0'
            }
            1 -> when (st.blLineTurnDir) {
                1 -> '3'
                2 -> '4'
                else -> '1'
            }
            else -> when (st.blLineTurnDir) {
                1 -> '5'
                2 -> '6'
                else -> '2'
            }
        }
        val d3 = when (st.blBlankMode) {
            0 -> '0'
            2 -> '2'
            else -> '1'
        }
        return "^${PIN}I$d0%02d$d3".format(Locale.US, magDeg)
    }

    fun sendBlIntercept() {
        if (_ui.value.status != ConnectionStatus.CONNECTED) return
        stopArcade(sendStop = false)
        pad8TimerJob?.cancel()
        pad8TimerJob = null
        _ui.update { it.copy(pad8TimerSec = null, showBlOverlay = true, arrivedPad = 0) }
        sendImmediate(buildBlInterceptCommand())
    }

    fun sendBlExit(overrideDir: Int = 0) {
        if (_ui.value.status != ConnectionStatus.CONNECTED) return
        stopArcade(sendStop = false)
        sendImmediate("^${PIN}E%04d".format(Locale.US, overrideDir.coerceIn(0, 2)))
    }

    fun sendCourseReset() {
        stopArcade(sendStop = false)
        pad8TimerJob?.cancel()
        pad8TimerJob = null
        _ui.update {
            it.copy(
                arrivedPad = 0,
                nextPad = 1,
                blStage = 0,
                blLaps = 0,
                courseSecs = 0,
                pad8TimerSec = null,
                showBlOverlay = false,
                isStuck = false,
            )
        }
        if (_ui.value.status == ConnectionStatus.CONNECTED) {
            sendImmediate("^${PIN}X0000")
        }
    }

    private fun sendImmediate(cmd: String) {
        appendLog("> $cmd")
        viewModelScope.launch {
            if (!tcp.sendCommand(cmd)) {
                _ui.update { it.copy(errorBanner = "Send failed: $cmd") }
            }
        }
    }

    private fun appendLog(entry: String) {
        _ui.update { state ->
            state.copy(logs = (state.logs + entry).takeLast(MAX_LOGS))
        }
    }

    override fun onCleared() {
        super.onCleared()
        holdJob?.cancel()
        pad8TimerJob?.cancel()
        tcp.disconnect()
    }
}
