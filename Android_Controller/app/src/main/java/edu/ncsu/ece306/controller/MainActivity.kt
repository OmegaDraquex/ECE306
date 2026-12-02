package edu.ncsu.ece306.controller

import android.os.Bundle
import androidx.activity.ComponentActivity
import androidx.activity.compose.setContent
import androidx.compose.foundation.BorderStroke
import androidx.compose.foundation.Canvas
import androidx.compose.foundation.background
import androidx.compose.foundation.horizontalScroll
import androidx.compose.foundation.gestures.awaitEachGesture
import androidx.compose.foundation.gestures.awaitFirstDown
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.PaddingValues
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.Spacer
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.size
import androidx.compose.foundation.layout.width
import androidx.compose.foundation.lazy.LazyColumn
import androidx.compose.foundation.lazy.items
import androidx.compose.foundation.lazy.rememberLazyListState
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.shape.CircleShape
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.foundation.verticalScroll
import androidx.compose.material.icons.Icons
import androidx.compose.material.icons.automirrored.rounded.RotateLeft
import androidx.compose.material.icons.automirrored.rounded.RotateRight
import androidx.compose.material.icons.rounded.DeleteOutline
import androidx.compose.material.icons.rounded.Explore
import androidx.compose.material.icons.rounded.Flag
import androidx.compose.material.icons.rounded.MyLocation
import androidx.compose.material.icons.rounded.PlayArrow
import androidx.compose.material.icons.rounded.Refresh
import androidx.compose.material.icons.rounded.RestartAlt
import androidx.compose.material.icons.rounded.Shield
import androidx.compose.material.icons.rounded.Stop
import androidx.compose.material.icons.rounded.Straighten
import androidx.compose.material.icons.rounded.Timer
import androidx.compose.material.icons.rounded.Tune
import androidx.compose.material3.Button
import androidx.compose.material3.ButtonDefaults
import androidx.compose.material3.Card
import androidx.compose.material3.CardDefaults
import androidx.compose.material3.FilterChip
import androidx.compose.material3.FilterChipDefaults
import androidx.compose.material3.Icon
import androidx.compose.material3.IconButton
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.OutlinedButton
import androidx.compose.material3.OutlinedTextField
import androidx.compose.material3.OutlinedTextFieldDefaults
import androidx.compose.material3.Surface
import androidx.compose.material3.Text
import androidx.compose.material3.darkColorScheme
import androidx.compose.runtime.Composable
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clip
import androidx.compose.ui.geometry.Offset
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.Path
import androidx.compose.ui.graphics.StrokeCap
import androidx.compose.ui.graphics.StrokeJoin
import androidx.compose.ui.graphics.drawscope.Stroke
import androidx.compose.ui.hapticfeedback.HapticFeedbackType
import androidx.compose.ui.input.pointer.pointerInput
import androidx.compose.ui.platform.LocalHapticFeedback
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.text.style.TextOverflow
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import androidx.lifecycle.compose.collectAsStateWithLifecycle
import androidx.lifecycle.viewmodel.compose.viewModel
import kotlin.math.PI
import kotlin.math.ceil
import kotlin.math.cos
import kotlin.math.floor
import kotlin.math.hypot
import kotlin.math.max
import kotlin.math.roundToInt
import kotlin.math.sin

class MainActivity : ComponentActivity() {
    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        setContent {
            MaterialTheme(
                colorScheme = darkColorScheme(
                    background = Color(0xFF0D1117),
                    surface = Color(0xFF161B22),
                    primary = Color(0xFF38BDF8),
                    secondary = Color(0xFF22C55E),
                    error = Color(0xFFEF4444),
                )
            ) {
                Surface(
                    modifier = Modifier.fillMaxSize(),
                    color = MaterialTheme.colorScheme.background,
                ) {
                    ControllerScreen()
                }
            }
        }
    }
}

@Composable
fun ControllerScreen(vm: ControllerViewModel = viewModel()) {
    val state by vm.ui.collectAsStateWithLifecycle()

    Column(
        modifier = Modifier
            .fillMaxSize()
            .padding(horizontal = 12.dp, vertical = 10.dp),
        verticalArrangement = Arrangement.spacedBy(8.dp),
    ) {
        ConnectionCard(
            state = state,
            onIpChange = vm::updateIp,
            onRefreshNtfy = vm::refreshFromNtfy,
            onToggleConnect = vm::toggleConnection,
        )

        TelemetryStrip(
            state = state,
            onProbe = vm::sendProbeTelemetry,
        )

        TelemetryCard(
            state = state,
            modifier = Modifier
                .fillMaxWidth()
                .weight(1f),
            onSwitchView = vm::setViewMode,
            onShowBlOverlay = vm::showBlStatusOverlay,
            onToggleMapHeading = vm::toggleMapHeadingMode,
            onClear = vm::clearTelemetry,
            onBlExit = { vm.sendBlExit(0) },
            onStop = vm::sendStop,
            onCourseReset = vm::sendCourseReset,
        )

        ControlDeck(
            state = state,
            blCommandPreview = vm.buildBlInterceptCommand(state),
            onSelectTab = vm::setControlTab,
            onSelectSpeedTier = vm::setSpeedTier,
            onArcadeVector = vm::updateArcadeVector,
            onArcadeRelease = { vm.stopArcade(sendStop = true) },
            onSelectDeg = vm::selectTurnAngle,
            onAdjustDeg = vm::adjustTurnAngle,
            onTurn = vm::sendTurn,
            onSelectDist = vm::selectDistCm,
            onDriveCm = { vm.sendDriveCm() },
            onProbe = vm::sendProbeTelemetry,
            onZeroMap = vm::zeroMap,
            onStop = vm::sendStop,
            onCalibrate = vm::sendCalibrate,
            onArrivedPad = vm::sendArrivedPad,
            onClearPad = vm::sendClearPad,
            onToggleTofGuard = vm::toggleTofGuard,
            onCalibrateTofStop = vm::sendCalibrateTofStop,
            onTogglePad8Timer = vm::togglePad8Timer,
            onSetBlApproachSide = vm::setBlApproachSide,
            onSetBlApproachDeg = vm::setBlApproachDeg,
            onSetBlLineTurnDir = vm::setBlLineTurnDir,
            onSetBlBlankMode = vm::setBlBlankMode,
            onSendBlIntercept = vm::sendBlIntercept,
            onSendBlExit = { vm.sendBlExit(0) },
            onCourseReset = vm::sendCourseReset,
            onIrCalStep = vm::sendIrCalStep,
        )
    }
}

@Composable
private fun ConnectionCard(
    state: ControllerUiState,
    onIpChange: (String) -> Unit,
    onRefreshNtfy: () -> Unit,
    onToggleConnect: () -> Unit,
) {
    val statusColor = when (state.status) {
        ConnectionStatus.CONNECTED -> Color(0xFF22C55E)
        ConnectionStatus.CONNECTING -> Color(0xFFF59E0B)
        ConnectionStatus.DISCONNECTED -> Color(0xFF64748B)
    }

    Card(
        colors = CardDefaults.cardColors(containerColor = Color(0xFF161B22)),
        shape = RoundedCornerShape(16.dp),
        border = BorderStroke(1.dp, Color(0xFF263040)),
    ) {
        Column(
            modifier = Modifier.padding(10.dp),
            verticalArrangement = Arrangement.spacedBy(6.dp),
        ) {
            Row(
                modifier = Modifier.fillMaxWidth(),
                verticalAlignment = Alignment.CenterVertically,
                horizontalArrangement = Arrangement.SpaceBetween,
            ) {
                Row(
                    verticalAlignment = Alignment.CenterVertically,
                    horizontalArrangement = Arrangement.spacedBy(8.dp),
                ) {
                    Box(
                        modifier = Modifier
                            .size(10.dp)
                            .clip(CircleShape)
                            .background(statusColor)
                    )
                    Text(
                        text = "ECE 306 RC",
                        fontWeight = FontWeight.Bold,
                        fontSize = 15.sp,
                        color = Color.White,
                    )
                }

                Row(horizontalArrangement = Arrangement.spacedBy(6.dp)) {
                    StatusPill(text = state.ssid, color = Color(0xFF1E293B))
                    StatusPill(text = "VBAT ${state.battery}", color = Color(0xFF1E293B))
                }
            }

            Row(
                modifier = Modifier.fillMaxWidth(),
                verticalAlignment = Alignment.CenterVertically,
                horizontalArrangement = Arrangement.spacedBy(6.dp),
            ) {
                OutlinedTextField(
                    value = state.ip,
                    onValueChange = onIpChange,
                    modifier = Modifier.weight(1f),
                    singleLine = true,
                    enabled = state.status == ConnectionStatus.DISCONNECTED,
                    placeholder = { Text("Car IP (e.g. 10.0.0.191)", fontSize = 13.sp) },
                    suffix = { Text(":${state.port}", fontSize = 12.sp, color = Color(0xFF94A3B8)) },
                    textStyle = MaterialTheme.typography.bodyMedium.copy(
                        fontFamily = FontFamily.Monospace,
                        color = Color.White,
                    ),
                    colors = OutlinedTextFieldDefaults.colors(
                        focusedBorderColor = Color(0xFF38BDF8),
                        unfocusedBorderColor = Color(0xFF334155),
                    ),
                )

                IconButton(
                    onClick = onRefreshNtfy,
                    modifier = Modifier
                        .size(46.dp)
                        .clip(RoundedCornerShape(12.dp))
                        .background(Color(0xFF1E293B)),
                ) {
                    Icon(
                        imageVector = Icons.Rounded.Refresh,
                        contentDescription = "Fetch IP from ntfy",
                        tint = Color(0xFF38BDF8),
                    )
                }

                Button(
                    onClick = onToggleConnect,
                    shape = RoundedCornerShape(12.dp),
                    contentPadding = PaddingValues(horizontal = 12.dp, vertical = 10.dp),
                    colors = ButtonDefaults.buttonColors(
                        containerColor = if (state.status == ConnectionStatus.DISCONNECTED) {
                            Color(0xFF0284C7)
                        } else {
                            Color(0xFFDC2626)
                        }
                    ),
                ) {
                    Text(
                        text = when (state.status) {
                            ConnectionStatus.DISCONNECTED -> "Connect"
                            ConnectionStatus.CONNECTING -> "Cancel"
                            ConnectionStatus.CONNECTED -> "Disconnect"
                        },
                        fontWeight = FontWeight.SemiBold,
                        color = Color.White,
                    )
                }
            }

            Text(
                text = state.errorBanner ?: state.ntfyStatus,
                fontSize = 11.sp,
                color = if (state.errorBanner != null) Color(0xFFFCA5A5) else Color(0xFF94A3B8),
                maxLines = 1,
                overflow = TextOverflow.Ellipsis,
            )
        }
    }
}

@Composable
private fun TelemetryStrip(
    state: ControllerUiState,
    onProbe: () -> Unit,
) {
    val angText = state.angleDeg?.let { "${it}°" } ?: "--"
    val tofText = when (val d = state.tofMm) {
        null, -1 -> "--"
        9999 -> "OUT"
        else -> "${d}mm"
    }

    Row(
        modifier = Modifier.fillMaxWidth(),
        horizontalArrangement = Arrangement.spacedBy(6.dp),
        verticalAlignment = Alignment.CenterVertically,
    ) {
        Row(
            modifier = Modifier
                .weight(1f)
                .horizontalScroll(rememberScrollState()),
            horizontalArrangement = Arrangement.spacedBy(6.dp),
            verticalAlignment = Alignment.CenterVertically,
        ) {
            StatusPill(text = "ANG $angText", color = Color(0xFF1E293B))
            StatusPill(text = "TOF $tofText", color = Color(0xFF1E293B))
            StatusPill(text = "XY ${state.odomXCm},${state.odomYCm}", color = Color(0xFF1E293B))
            if (state.courseSecs > 0 || state.blStage > 0 || state.arrivedPad > 0) {
                StatusPill(text = "T:${state.courseSecs}s", color = Color(0xFF0F3A52))
            }
            if (state.arrivedPad in 1..8) {
                StatusPill(text = "PAD 0${state.arrivedPad}", color = Color(0xFF15803D))
            }
            if (state.isStuck) {
                StatusPill(text = "STUCK!", color = Color(0xFFB91C1C))
            }
        }
        OutlinedButton(
            onClick = onProbe,
            enabled = state.status == ConnectionStatus.CONNECTED,
            shape = RoundedCornerShape(8.dp),
            contentPadding = PaddingValues(horizontal = 8.dp, vertical = 4.dp),
            modifier = Modifier.height(28.dp),
            border = BorderStroke(1.dp, Color(0xFF334155)),
        ) {
            Icon(
                imageVector = Icons.Rounded.Explore,
                contentDescription = "Read Angle",
                tint = if (state.status == ConnectionStatus.CONNECTED) Color(0xFF38BDF8) else Color(0xFF475569),
                modifier = Modifier.size(14.dp),
            )
            Spacer(Modifier.width(4.dp))
            Text(
                text = "Probe",
                fontSize = 11.sp,
                color = if (state.status == ConnectionStatus.CONNECTED) Color(0xFF38BDF8) else Color(0xFF475569),
            )
        }
    }
}

@Composable
private fun StatusPill(text: String, color: Color) {
    Box(
        modifier = Modifier
            .clip(RoundedCornerShape(8.dp))
            .background(color)
            .padding(horizontal = 8.dp, vertical = 4.dp)
    ) {
        Text(
            text = text,
            fontSize = 11.sp,
            fontFamily = FontFamily.Monospace,
            color = Color(0xFFE2E8F0),
            maxLines = 1,
            overflow = TextOverflow.Ellipsis,
        )
    }
}

@Composable
private fun TelemetryCard(
    state: ControllerUiState,
    modifier: Modifier = Modifier,
    onSwitchView: (TelemetryViewMode) -> Unit,
    onShowBlOverlay: () -> Unit,
    onToggleMapHeading: () -> Unit,
    onClear: () -> Unit,
    onBlExit: () -> Unit,
    onStop: () -> Unit,
    onCourseReset: () -> Unit,
) {
    val blOverlayActive = state.blStage in 1..7 && state.showBlOverlay

    Card(
        modifier = modifier,
        colors = CardDefaults.cardColors(containerColor = Color(0xFF161B22)),
        shape = RoundedCornerShape(16.dp),
        border = BorderStroke(
            width = if (state.blStage in 1..6) 1.5.dp else 1.dp,
            color = if (state.blStage in 1..6) Color(0xFFF59E0B) else Color(0xFF263040),
        ),
    ) {
        Column(modifier = Modifier.fillMaxSize().padding(8.dp)) {
            Row(
                modifier = Modifier.fillMaxWidth(),
                verticalAlignment = Alignment.CenterVertically,
                horizontalArrangement = Arrangement.SpaceBetween,
            ) {
                Row(
                    modifier = Modifier.weight(1f).horizontalScroll(rememberScrollState()),
                    horizontalArrangement = Arrangement.spacedBy(6.dp),
                ) {
                    if (state.blStage in 1..7) {
                        FilterChip(
                            selected = blOverlayActive,
                            onClick = onShowBlOverlay,
                            label = { Text("BL Live", fontSize = 12.sp) },
                            colors = FilterChipDefaults.filterChipColors(
                                selectedContainerColor = Color(0xFFD97706),
                                selectedLabelColor = Color.White,
                            ),
                        )
                    }
                    FilterChip(
                        selected = !blOverlayActive && state.viewMode == TelemetryViewMode.MAP_2D,
                        onClick = { onSwitchView(TelemetryViewMode.MAP_2D) },
                        label = { Text("2D Map", fontSize = 12.sp) },
                        colors = FilterChipDefaults.filterChipColors(
                            selectedContainerColor = Color(0xFF0284C7),
                            selectedLabelColor = Color.White,
                        ),
                    )
                    FilterChip(
                        selected = !blOverlayActive && state.viewMode == TelemetryViewMode.RAW_LOG,
                        onClick = { onSwitchView(TelemetryViewMode.RAW_LOG) },
                        label = { Text("Log (${state.logs.size})", fontSize = 12.sp) },
                        colors = FilterChipDefaults.filterChipColors(
                            selectedContainerColor = Color(0xFF0284C7),
                            selectedLabelColor = Color.White,
                        ),
                    )
                    if (!blOverlayActive && state.viewMode == TelemetryViewMode.MAP_2D) {
                        FilterChip(
                            selected = state.headingUpRelative,
                            onClick = onToggleMapHeading,
                            label = { Text(if (state.headingUpRelative) "Start↑" else "IMU°", fontSize = 11.sp) },
                            colors = FilterChipDefaults.filterChipColors(
                                selectedContainerColor = Color(0xFF1E293B),
                                selectedLabelColor = Color(0xFF38BDF8),
                            ),
                        )
                    }
                }

                IconButton(onClick = onClear, modifier = Modifier.size(34.dp)) {
                    Icon(
                        imageVector = Icons.Rounded.DeleteOutline,
                        contentDescription = "Clear",
                        tint = Color(0xFF94A3B8),
                    )
                }
            }

            Spacer(modifier = Modifier.height(4.dp))

            if (blOverlayActive) {
                BlStatusOverlay(
                    state = state,
                    modifier = Modifier.fillMaxSize(),
                    onBlExit = onBlExit,
                    onStop = onStop,
                    onCourseReset = onCourseReset,
                )
            } else {
                when (state.viewMode) {
                    TelemetryViewMode.MAP_2D -> MapCanvasBox(
                        points = state.mapPoints,
                        wallDots = state.wallDots,
                        liveHeadingDeg = state.angleDeg,
                        baseHeadingDeg = state.baseHeadingDeg,
                        headingUpRelative = state.headingUpRelative,
                        liveTofMm = state.tofMm,
                        odomX = state.odomXCm,
                        odomY = state.odomYCm,
                        modifier = Modifier.fillMaxSize(),
                    )
                    TelemetryViewMode.RAW_LOG -> RawLogBox(
                        logs = state.logs,
                        modifier = Modifier.fillMaxSize(),
                    )
                }
            }
        }
    }
}

@Composable
private fun BlStatusOverlay(
    state: ControllerUiState,
    modifier: Modifier = Modifier,
    onBlExit: () -> Unit,
    onStop: () -> Unit,
    onCourseReset: () -> Unit,
) {
    val stageTitle = when (state.blStage) {
        1 -> "BL START — APPROACHING"
        2 -> "INTERCEPT — 5s TA PAUSE"
        3 -> "BL TURN — ALIGN & 5s PAUSE"
        4 -> "BL TRAVEL — FOLLOWING LINE"
        5 -> "BL CIRCLE — LOOPING"
        6 -> "BL EXIT — CLEARING >2 FT"
        7 -> "BL STOP — COURSE COMPLETE!"
        else -> "IDLE"
    }
    val stageAccent = when (state.blStage) {
        7 -> Color(0xFF22C55E)
        5 -> if (state.blLaps >= 2) Color(0xFF22C55E) else Color(0xFF38BDF8)
        2, 3 -> Color(0xFFF59E0B)
        else -> Color(0xFF38BDF8)
    }
    val exitReady = state.blStage in 1..6 && state.blLaps >= 2
    val connected = state.status == ConnectionStatus.CONNECTED

    Column(
        modifier = modifier
            .clip(RoundedCornerShape(12.dp))
            .background(Color(0xFF0B0F14))
            .padding(12.dp),
        verticalArrangement = Arrangement.SpaceBetween,
    ) {
        Column(verticalArrangement = Arrangement.spacedBy(6.dp)) {
            Row(
                modifier = Modifier.fillMaxWidth(),
                horizontalArrangement = Arrangement.SpaceBetween,
                verticalAlignment = Alignment.CenterVertically,
            ) {
                Text(
                    text = "AUTONOMOUS BLACK LINE",
                    fontSize = 11.sp,
                    fontWeight = FontWeight.Bold,
                    fontFamily = FontFamily.Monospace,
                    color = Color(0xFF94A3B8),
                )
                Text(
                    text = "TIME ${state.courseSecs}s • HDG ${state.angleDeg?.let { "${it}°" } ?: "--"}",
                    fontSize = 12.sp,
                    fontWeight = FontWeight.Bold,
                    fontFamily = FontFamily.Monospace,
                    color = Color(0xFFE2E8F0),
                )
            }

            Box(
                modifier = Modifier
                    .fillMaxWidth()
                    .clip(RoundedCornerShape(10.dp))
                    .background(stageAccent.copy(alpha = 0.16f))
                    .padding(horizontal = 12.dp, vertical = 8.dp),
            ) {
                Text(
                    text = stageTitle,
                    fontSize = 18.sp,
                    fontWeight = FontWeight.ExtraBold,
                    fontFamily = FontFamily.Monospace,
                    color = stageAccent,
                    maxLines = 1,
                    overflow = TextOverflow.Ellipsis,
                )
            }
        }

        Box(
            modifier = Modifier
                .fillMaxWidth()
                .clip(RoundedCornerShape(12.dp))
                .background(if (exitReady) Color(0xFF14532D) else Color(0xFF131B26))
                .padding(horizontal = 14.dp, vertical = 10.dp),
        ) {
            Column(
                modifier = Modifier.fillMaxWidth(),
                horizontalAlignment = Alignment.CenterHorizontally,
            ) {
                Text(
                    text = "CIRCLE LAPS: ${state.blLaps} / 2+",
                    fontSize = 26.sp,
                    fontWeight = FontWeight.ExtraBold,
                    fontFamily = FontFamily.Monospace,
                    color = if (exitReady || state.blStage == 7) Color(0xFF4ADE80) else Color.White,
                )
                Text(
                    text = when {
                        state.blStage == 7 -> "Success! Car stopped safely outside circle."
                        exitReady -> "2+ circles reached! Wait for TA confirm, then tap BL EXIT."
                        state.blStage in 1..4 -> "HANDS OFF — Place phone down until 2 circles complete."
                        else -> "Counting full 360° revolutions via 9-DOF IMU..."
                    },
                    fontSize = 11.sp,
                    color = if (exitReady) Color(0xFFBBF7D0) else Color(0xFF94A3B8),
                    maxLines = 1,
                    overflow = TextOverflow.Ellipsis,
                )
            }
        }

        Row(
            modifier = Modifier.fillMaxWidth(),
            horizontalArrangement = Arrangement.spacedBy(8.dp),
        ) {
            if (state.blStage == 7) {
                Button(
                    onClick = onCourseReset,
                    enabled = connected,
                    modifier = Modifier.fillMaxWidth().height(42.dp),
                    shape = RoundedCornerShape(12.dp),
                    colors = ButtonDefaults.buttonColors(containerColor = Color(0xFF0284C7)),
                ) {
                    Icon(Icons.Rounded.RestartAlt, contentDescription = null)
                    Spacer(Modifier.width(6.dp))
                    Text("RESET FOR NEW RUN (^1234X)", fontWeight = FontWeight.Bold)
                }
            } else {
                Button(
                    onClick = onBlExit,
                    enabled = connected && state.blStage in 1..6,
                    modifier = Modifier.weight(1f).height(42.dp),
                    shape = RoundedCornerShape(12.dp),
                    colors = ButtonDefaults.buttonColors(
                        containerColor = if (exitReady) Color(0xFF16A34A) else Color(0xFF1E3A2F),
                    ),
                ) {
                    Text(
                        text = if (exitReady) "BL EXIT NOW (^1234E)" else "BL EXIT (^1234E)",
                        fontWeight = FontWeight.ExtraBold,
                        color = Color.White,
                    )
                }
                Button(
                    onClick = onStop,
                    enabled = connected,
                    modifier = Modifier.width(96.dp).height(42.dp),
                    shape = RoundedCornerShape(12.dp),
                    colors = ButtonDefaults.buttonColors(containerColor = Color(0xFFDC2626)),
                ) {
                    Text("STOP", fontWeight = FontWeight.ExtraBold, color = Color.White)
                }
            }
        }
    }
}

@Composable
private fun MapCanvasBox(
    points: List<MapPoint>,
    wallDots: List<WallDot>,
    liveHeadingDeg: Int?,
    baseHeadingDeg: Int?,
    headingUpRelative: Boolean,
    liveTofMm: Int?,
    odomX: Int,
    odomY: Int,
    modifier: Modifier = Modifier,
) {
    val rawX = points.lastOrNull()?.xCm ?: odomX
    val rawY = points.lastOrNull()?.yCm ?: odomY
    val rawH = liveHeadingDeg ?: points.lastOrNull()?.headingDeg ?: 0
    val dispH = RoverMapMath.displayHeadingDeg(rawH, baseHeadingDeg, headingUpRelative)

    val dispPoints = remember(points, baseHeadingDeg, headingUpRelative) {
        points.map { RoverMapMath.rotateForDisplay(it.xCm.toFloat(), it.yCm.toFloat(), baseHeadingDeg, headingUpRelative) }
    }
    val dispWalls = remember(wallDots, baseHeadingDeg, headingUpRelative) {
        wallDots.map { RoverMapMath.rotateForDisplay(it.xCm, it.yCm, baseHeadingDeg, headingUpRelative) }
    }
    val (dispCurX, dispCurY) = RoverMapMath.rotateForDisplay(
        rawX.toFloat(),
        rawY.toFloat(),
        baseHeadingDeg,
        headingUpRelative,
    )

    // Keep map framing smooth by computing world scale once
    var chosenGridCm by remember { mutableStateOf(25f) }

    Box(
        modifier = modifier
            .clip(RoundedCornerShape(12.dp))
            .background(Color(0xFF0B0F14)),
    ) {
        Canvas(modifier = Modifier.fillMaxSize()) {
            val w = size.width
            val h = size.height

            val boundWalls = dispWalls.filter { (wx, wy) ->
                hypot(wx - dispCurX, wy - dispCurY) <= 140f
            }
            val allX = dispPoints.map { it.first } + boundWalls.map { it.first } + listOf(0f, dispCurX)
            val allY = dispPoints.map { it.second } + boundWalls.map { it.second } + listOf(0f, dispCurY)

            val minX = allX.minOrNull() ?: 0f
            val maxX = allX.maxOrNull() ?: 0f
            val minY = allY.minOrNull() ?: 0f
            val maxY = allY.maxOrNull() ?: 0f

            val spanX = max(70f, maxX - minX)
            val spanY = max(70f, maxY - minY)
            val pad = 28.dp.toPx()
            val scale = minOf((w - 2 * pad) / spanX, (h - 2 * pad) / spanY).coerceAtLeast(0.5f)

            val midX = (minX + maxX) / 2f
            val midY = (minY + maxY) / 2f
            fun toScreen(xCm: Float, yCm: Float): Offset = Offset(
                x = w / 2f + (xCm - midX) * scale,
                y = h / 2f - (yCm - midY) * scale,
            )

            // True world-space metric grid synced to current scale
            val targetPx = 36.dp.toPx()
            val gridStepCm = listOf(10f, 25f, 50f, 100f).firstOrNull { it * scale >= targetPx } ?: 100f
            chosenGridCm = gridStepCm

            val worldLeft = midX - (w / 2f) / scale
            val worldRight = midX + (w / 2f) / scale
            val worldBottom = midY - (h / 2f) / scale
            val worldTop = midY + (h / 2f) / scale

            var gx = ceil(worldLeft / gridStepCm) * gridStepCm
            while (gx <= worldRight) {
                val sx = w / 2f + (gx - midX) * scale
                val isAxis = kotlin.math.abs(gx) < 0.01f
                drawLine(
                    color = if (isAxis) Color(0xFF334155) else Color(0xFF16202E),
                    start = Offset(sx, 0f),
                    end = Offset(sx, h),
                    strokeWidth = if (isAxis) 1.5f else 1f,
                )
                gx += gridStepCm
            }
            var gy = ceil(worldBottom / gridStepCm) * gridStepCm
            while (gy <= worldTop) {
                val sy = h / 2f - (gy - midY) * scale
                val isAxis = kotlin.math.abs(gy) < 0.01f
                drawLine(
                    color = if (isAxis) Color(0xFF334155) else Color(0xFF16202E),
                    start = Offset(0f, sy),
                    end = Offset(w, sy),
                    strokeWidth = if (isAxis) 1.5f else 1f,
                )
                gy += gridStepCm
            }

            // Origin marker (0,0)
            drawCircle(Color(0xFF64748B), radius = 4.dp.toPx(), center = toScreen(0f, 0f))

            // ToF obstacle wall dots
            dispWalls.forEach { (wx, wy) ->
                drawCircle(Color(0xFFF59E0B), radius = 2.8.dp.toPx(), center = toScreen(wx, wy))
            }

            // Odometry path polyline
            if (dispPoints.size >= 2) {
                val path = Path()
                dispPoints.forEachIndexed { idx, (px, py) ->
                    val p = toScreen(px, py)
                    if (idx == 0) path.moveTo(p.x, p.y) else path.lineTo(p.x, p.y)
                }
                drawPath(
                    path = path,
                    color = Color(0xFF38BDF8),
                    style = Stroke(width = 3.dp.toPx(), cap = StrokeCap.Round, join = StrokeJoin.Round),
                )
            }

            // Live ToF beam ray starting from front bumper (~8 cm ahead of axle)
            val headPos = toScreen(dispCurX, dispCurY)
            val rad = dispH * PI / 180.0
            val sinH = sin(rad).toFloat()
            val cosH = cos(rad).toFloat()
            if (liveTofMm != null && liveTofMm in 15..1950) {
                val bumperX = dispCurX + sinH * RoverMapMath.TOF_PIVOT_OFFSET_CM
                val bumperY = dispCurY + cosH * RoverMapMath.TOF_PIVOT_OFFSET_CM
                val distCm = liveTofMm / 10f + RoverMapMath.TOF_PIVOT_OFFSET_CM
                val hit = toScreen(
                    dispCurX + sinH * distCm,
                    dispCurY + cosH * distCm,
                )
                drawLine(Color(0x99F59E0B), toScreen(bumperX, bumperY), hit, strokeWidth = 2.dp.toPx())
                drawCircle(Color(0xFFEF4444), radius = 4.dp.toPx(), center = hit)
            }

            // Directional rover triangle + axle pivot dot
            val noseR = 13.dp.toPx()
            val tailR = 8.dp.toPx()
            val perpX = cosH
            val perpY = sinH
            val nose = Offset(headPos.x + sinH * noseR, headPos.y - cosH * noseR)
            val leftWing = Offset(
                headPos.x - sinH * tailR - perpX * (tailR * 0.85f),
                headPos.y + cosH * tailR - perpY * (tailR * 0.85f),
            )
            val rightWing = Offset(
                headPos.x - sinH * tailR + perpX * (tailR * 0.85f),
                headPos.y + cosH * tailR + perpY * (tailR * 0.85f),
            )
            val roverShape = Path().apply {
                moveTo(nose.x, nose.y)
                lineTo(rightWing.x, rightWing.y)
                lineTo(leftWing.x, leftWing.y)
                close()
            }
            drawPath(roverShape, color = Color(0xFF22C55E))
            drawPath(roverShape, color = Color.White, style = Stroke(width = 1.6.dp.toPx()))
            drawCircle(Color(0xFF0B0F14), radius = 2.2.dp.toPx(), center = headPos)

            // Bottom-right world scale bar corresponding to 1 metric grid step
            val barPx = gridStepCm * scale
            val barX2 = w - 12.dp.toPx()
            val barX1 = barX2 - barPx
            val barY = h - 12.dp.toPx()
            drawLine(Color(0xFF94A3B8), Offset(barX1, barY), Offset(barX2, barY), strokeWidth = 2.dp.toPx())
            drawLine(Color(0xFF94A3B8), Offset(barX1, barY - 4.dp.toPx()), Offset(barX1, barY + 4.dp.toPx()), strokeWidth = 1.5.dp.toPx())
            drawLine(Color(0xFF94A3B8), Offset(barX2, barY - 4.dp.toPx()), Offset(barX2, barY + 4.dp.toPx()), strokeWidth = 1.5.dp.toPx())
        }

        val hdgLabel = if (headingUpRelative && baseHeadingDeg != null) {
            "Hdg:${dispH}°↑"
        } else {
            "Hdg:${rawH}°"
        }
        Text(
            text = if (liveHeadingDeg == null && points.isEmpty()) {
                "Connect or tap Probe to read car telemetry"
            } else {
                "Pos:(${dispCurX.roundToInt()},${dispCurY.roundToInt()})cm  $hdgLabel  Walls:${wallDots.size}"
            },
            fontFamily = FontFamily.Monospace,
            fontSize = 11.sp,
            color = Color(0xFFCBD5E1),
            modifier = Modifier
                .align(Alignment.TopStart)
                .padding(8.dp)
                .clip(RoundedCornerShape(6.dp))
                .background(Color(0xAA0F172A))
                .padding(horizontal = 8.dp, vertical = 4.dp),
        )

        Text(
            text = "Grid ${chosenGridCm.toInt()}cm",
            fontFamily = FontFamily.Monospace,
            fontSize = 10.sp,
            color = Color(0xFF94A3B8),
            modifier = Modifier
                .align(Alignment.BottomEnd)
                .padding(end = 12.dp, bottom = 18.dp),
        )
    }
}

@Composable
private fun RawLogBox(logs: List<String>, modifier: Modifier = Modifier) {
    val listState = rememberLazyListState()
    LaunchedEffect(logs.size) {
        if (logs.isNotEmpty()) {
            listState.scrollToItem(logs.lastIndex)
        }
    }

    LazyColumn(
        state = listState,
        modifier = modifier
            .clip(RoundedCornerShape(12.dp))
            .background(Color(0xFF0B0F14))
            .padding(8.dp),
        verticalArrangement = Arrangement.spacedBy(2.dp),
    ) {
        items(logs) { line ->
            Text(
                text = line,
                fontFamily = FontFamily.Monospace,
                fontSize = 11.sp,
                color = when {
                    line.startsWith(">") -> Color(0xFF38BDF8)
                    line.startsWith("[ntfy]") -> Color(0xFF22C55E)
                    line.contains("#TEL") -> Color(0xFFFCD34D)
                    else -> Color(0xFFCBD5E1)
                },
            )
        }
    }
}

@Composable
private fun ControlDeck(
    state: ControllerUiState,
    blCommandPreview: String,
    onSelectTab: (Int) -> Unit,
    onSelectSpeedTier: (Int) -> Unit,
    onArcadeVector: (Int, Int) -> Unit,
    onArcadeRelease: () -> Unit,
    onSelectDeg: (Int) -> Unit,
    onAdjustDeg: (Int) -> Unit,
    onTurn: (Char) -> Unit,
    onSelectDist: (Int) -> Unit,
    onDriveCm: () -> Unit,
    onProbe: () -> Unit,
    onZeroMap: () -> Unit,
    onStop: () -> Unit,
    onCalibrate: () -> Unit,
    onArrivedPad: (Int) -> Unit,
    onClearPad: () -> Unit,
    onToggleTofGuard: () -> Unit,
    onCalibrateTofStop: () -> Unit,
    onTogglePad8Timer: () -> Unit,
    onSetBlApproachSide: (Int) -> Unit,
    onSetBlApproachDeg: (Int) -> Unit,
    onSetBlLineTurnDir: (Int) -> Unit,
    onSetBlBlankMode: (Int) -> Unit,
    onSendBlIntercept: () -> Unit,
    onSendBlExit: () -> Unit,
    onCourseReset: () -> Unit,
    onIrCalStep: (Int) -> Unit,
) {
    val enabled = state.status == ConnectionStatus.CONNECTED
    val isBlLocked = state.blStage in 1..6
    val rcEnabled = enabled && !isBlLocked
    val tierNames = listOf("Slow", "Med", "Fast")

    Card(
        colors = CardDefaults.cardColors(containerColor = Color(0xFF161B22)),
        shape = RoundedCornerShape(16.dp),
        border = BorderStroke(1.dp, Color(0xFF263040)),
    ) {
        Column(
            modifier = Modifier.fillMaxWidth().padding(10.dp),
            verticalArrangement = Arrangement.spacedBy(8.dp),
        ) {
            // Deck Tab Row + Speed Tier / Demo Status
            Row(
                modifier = Modifier.fillMaxWidth(),
                verticalAlignment = Alignment.CenterVertically,
                horizontalArrangement = Arrangement.SpaceBetween,
            ) {
                Row(
                    modifier = Modifier.horizontalScroll(rememberScrollState()),
                    horizontalArrangement = Arrangement.spacedBy(5.dp),
                ) {
                    FilterChip(
                        selected = state.controlTab == 0,
                        onClick = { onSelectTab(0) },
                        label = { Text("Arcade", fontSize = 11.sp) },
                        colors = FilterChipDefaults.filterChipColors(
                            selectedContainerColor = Color(0xFF0284C7),
                            selectedLabelColor = Color.White,
                        ),
                    )
                    FilterChip(
                        selected = state.controlTab == 1,
                        onClick = { onSelectTab(1) },
                        label = { Text("Prec", fontSize = 11.sp) },
                        colors = FilterChipDefaults.filterChipColors(
                            selectedContainerColor = Color(0xFF0284C7),
                            selectedLabelColor = Color.White,
                        ),
                    )
                    FilterChip(
                        selected = state.controlTab == 2,
                        onClick = { onSelectTab(2) },
                        label = { Text("Proj 10", fontSize = 11.sp) },
                        colors = FilterChipDefaults.filterChipColors(
                            selectedContainerColor = Color(0xFFD97706),
                            selectedLabelColor = Color.White,
                        ),
                    )
                }

                if (state.controlTab != 2) {
                    Row(horizontalArrangement = Arrangement.spacedBy(4.dp)) {
                        tierNames.forEachIndexed { idx, name ->
                            FilterChip(
                                selected = state.speedTier == idx,
                                onClick = { onSelectSpeedTier(idx) },
                                label = { Text(name, fontSize = 11.sp) },
                                colors = FilterChipDefaults.filterChipColors(
                                    selectedContainerColor = Color(0xFF22C55E),
                                    selectedLabelColor = Color.Black,
                                ),
                            )
                        }
                    }
                } else {
                    Row(horizontalArrangement = Arrangement.spacedBy(5.dp)) {
                        StatusPill(
                            text = if (state.irCalibrated) "IR CAL ✓" else "IR RAW",
                            color = if (state.irCalibrated) Color(0xFF15803D) else Color(0xFF334155),
                        )
                    }
                }
            }

            if (state.controlTab == 0) {
                // Quick Project 10 Bar right above the Arcade Pad
                Row(
                    modifier = Modifier.fillMaxWidth(),
                    horizontalArrangement = Arrangement.spacedBy(6.dp),
                    verticalAlignment = Alignment.CenterVertically,
                ) {
                    Button(
                        onClick = { onArrivedPad(state.nextPad) },
                        enabled = rcEnabled,
                        modifier = Modifier.weight(1f).height(34.dp),
                        shape = RoundedCornerShape(10.dp),
                        contentPadding = PaddingValues(horizontal = 10.dp, vertical = 2.dp),
                        colors = ButtonDefaults.buttonColors(containerColor = Color(0xFF16A34A)),
                    ) {
                        Icon(Icons.Rounded.Flag, contentDescription = null, modifier = Modifier.size(15.dp))
                        Spacer(Modifier.width(4.dp))
                        Text("Arrived 0${state.nextPad}", fontSize = 12.sp, fontWeight = FontWeight.Bold)
                    }

                    if (state.arrivedPad > 0) {
                        OutlinedButton(
                            onClick = onClearPad,
                            enabled = rcEnabled,
                            modifier = Modifier.height(34.dp),
                            shape = RoundedCornerShape(10.dp),
                            contentPadding = PaddingValues(horizontal = 10.dp, vertical = 2.dp),
                        ) { Text("Clr", fontSize = 11.sp) }
                    }

                    OutlinedButton(
                        onClick = onToggleTofGuard,
                        enabled = enabled,
                        modifier = Modifier.height(34.dp),
                        shape = RoundedCornerShape(10.dp),
                        contentPadding = PaddingValues(horizontal = 10.dp, vertical = 2.dp),
                        border = BorderStroke(
                            1.dp,
                            if (state.tofGuardEnabled) Color(0xFF38BDF8) else Color(0xFFF59E0B),
                        ),
                    ) {
                        Icon(
                            Icons.Rounded.Shield,
                            contentDescription = "ToF Auto-Stop",
                            tint = if (state.tofGuardEnabled) Color(0xFF38BDF8) else Color(0xFFF59E0B),
                            modifier = Modifier.size(14.dp),
                        )
                        Spacer(Modifier.width(4.dp))
                        Text(
                            text = if (state.tofGuardEnabled) "TOF ${state.tofStopMm}mm" else "TOF OFF",
                            fontSize = 11.sp,
                            fontWeight = FontWeight.Bold,
                            color = if (state.tofGuardEnabled) Color(0xFF38BDF8) else Color(0xFFF59E0B),
                        )
                    }
                }

                // TAB 0: Continuous 2D Virtual Arcade Pad + Emergency STOP + CAL
                Row(
                    modifier = Modifier.fillMaxWidth(),
                    horizontalArrangement = Arrangement.spacedBy(10.dp),
                    verticalAlignment = Alignment.CenterVertically,
                ) {
                    ArcadePad(
                        enabled = rcEnabled,
                        lockedHint = if (isBlLocked) "HANDS OFF • BL ACTIVE" else null,
                        thrStep = state.arcadeThr,
                        steerStep = state.arcadeSteer,
                        modifier = Modifier.weight(1f).height(166.dp),
                        onVectorChange = onArcadeVector,
                        onRelease = onArcadeRelease,
                    )

                    Column(
                        modifier = Modifier.width(108.dp).height(166.dp),
                        verticalArrangement = Arrangement.spacedBy(6.dp),
                    ) {
                        Button(
                            onClick = onStop,
                            enabled = enabled,
                            modifier = Modifier.fillMaxWidth().weight(1f),
                            shape = RoundedCornerShape(14.dp),
                            colors = ButtonDefaults.buttonColors(
                                containerColor = Color(0xFFDC2626),
                                disabledContainerColor = Color(0xFF451A1A),
                            ),
                        ) {
                            Column(horizontalAlignment = Alignment.CenterHorizontally) {
                                Icon(Icons.Rounded.Stop, contentDescription = "Stop", tint = Color.White)
                                Text("STOP", fontWeight = FontWeight.ExtraBold, color = Color.White)
                            }
                        }

                        Row(
                            modifier = Modifier.fillMaxWidth().height(36.dp),
                            horizontalArrangement = Arrangement.spacedBy(6.dp),
                        ) {
                            SpinNudgeButton(
                                label = "◄",
                                enabled = rcEnabled,
                                modifier = Modifier.weight(1f).fillMaxSize(),
                                onPress = { onArcadeVector(0, -1) },
                                onRelease = onArcadeRelease,
                            )
                            SpinNudgeButton(
                                label = "►",
                                enabled = rcEnabled,
                                modifier = Modifier.weight(1f).fillMaxSize(),
                                onPress = { onArcadeVector(0, 1) },
                                onRelease = onArcadeRelease,
                            )
                        }

                        OutlinedButton(
                            onClick = onCalibrate,
                            enabled = rcEnabled,
                            modifier = Modifier.fillMaxWidth().height(38.dp),
                            shape = RoundedCornerShape(12.dp),
                            contentPadding = PaddingValues(horizontal = 6.dp),
                            border = BorderStroke(1.dp, if (rcEnabled) Color(0xFFF59E0B) else Color(0xFF334155)),
                        ) {
                            Icon(
                                imageVector = Icons.Rounded.Tune,
                                contentDescription = "Calibrate",
                                tint = if (rcEnabled) Color(0xFFF59E0B) else Color(0xFF475569),
                                modifier = Modifier.size(16.dp),
                            )
                            Spacer(Modifier.width(4.dp))
                            Text(
                                text = "CAL",
                                fontSize = 12.sp,
                                fontWeight = FontWeight.Bold,
                                color = if (rcEnabled) Color(0xFFF59E0B) else Color(0xFF475569),
                            )
                        }
                    }
                }
            } else if (state.controlTab == 1) {
                // TAB 1: Precision Turns + Exact-cm Optical Flow Moves + Utility Row
                val angles = listOf(45, 90, 180)
                val dists = listOf(15, 25, 50, 100)

                Row(
                    modifier = Modifier.fillMaxWidth(),
                    verticalAlignment = Alignment.CenterVertically,
                    horizontalArrangement = Arrangement.spacedBy(6.dp),
                ) {
                    angles.forEach { deg ->
                        FilterChip(
                            selected = state.selectedTurnDeg == deg,
                            onClick = { onSelectDeg(deg) },
                            label = { Text("${deg}°", fontSize = 11.sp) },
                        )
                    }
                    OutlinedButton(
                        onClick = { onAdjustDeg(-15) },
                        contentPadding = PaddingValues(horizontal = 8.dp, vertical = 2.dp),
                        modifier = Modifier.height(32.dp),
                    ) { Text("-15°", fontSize = 11.sp) }
                    OutlinedButton(
                        onClick = { onAdjustDeg(15) },
                        contentPadding = PaddingValues(horizontal = 8.dp, vertical = 2.dp),
                        modifier = Modifier.height(32.dp),
                    ) { Text("+15°", fontSize = 11.sp) }
                }

                Row(
                    modifier = Modifier.fillMaxWidth(),
                    horizontalArrangement = Arrangement.spacedBy(8.dp),
                ) {
                    Button(
                        onClick = { onTurn('L') },
                        enabled = rcEnabled,
                        modifier = Modifier.weight(1f).height(46.dp),
                        shape = RoundedCornerShape(12.dp),
                        colors = ButtonDefaults.buttonColors(containerColor = Color(0xFF1E293B)),
                    ) {
                        Icon(Icons.AutoMirrored.Rounded.RotateLeft, contentDescription = "Turn Left")
                        Spacer(Modifier.width(4.dp))
                        Text("${state.selectedTurnDeg}° L", fontWeight = FontWeight.SemiBold, fontSize = 13.sp)
                    }

                    Button(
                        onClick = onStop,
                        enabled = enabled,
                        modifier = Modifier.width(86.dp).height(46.dp),
                        shape = RoundedCornerShape(12.dp),
                        colors = ButtonDefaults.buttonColors(
                            containerColor = Color(0xFFDC2626),
                            disabledContainerColor = Color(0xFF451A1A),
                        ),
                    ) {
                        Text("STOP", fontWeight = FontWeight.ExtraBold, color = Color.White, fontSize = 12.sp)
                    }

                    Button(
                        onClick = { onTurn('R') },
                        enabled = rcEnabled,
                        modifier = Modifier.weight(1f).height(46.dp),
                        shape = RoundedCornerShape(12.dp),
                        colors = ButtonDefaults.buttonColors(containerColor = Color(0xFF1E293B)),
                    ) {
                        Text("${state.selectedTurnDeg}° R", fontWeight = FontWeight.SemiBold, fontSize = 13.sp)
                        Spacer(Modifier.width(4.dp))
                        Icon(Icons.AutoMirrored.Rounded.RotateRight, contentDescription = "Turn Right")
                    }
                }

                // Exact-cm Optical Flow Drive Row
                Row(
                    modifier = Modifier.fillMaxWidth(),
                    verticalAlignment = Alignment.CenterVertically,
                    horizontalArrangement = Arrangement.spacedBy(6.dp),
                ) {
                    dists.forEach { cm ->
                        FilterChip(
                            selected = state.selectedDistCm == cm,
                            onClick = { onSelectDist(cm) },
                            label = { Text("${cm}cm", fontSize = 11.sp) },
                        )
                    }
                    Spacer(modifier = Modifier.weight(1f))
                    Button(
                        onClick = onDriveCm,
                        enabled = rcEnabled,
                        shape = RoundedCornerShape(10.dp),
                        contentPadding = PaddingValues(horizontal = 12.dp, vertical = 6.dp),
                        colors = ButtonDefaults.buttonColors(containerColor = Color(0xFF0284C7)),
                    ) {
                        Icon(Icons.Rounded.Straighten, contentDescription = null, modifier = Modifier.size(16.dp))
                        Spacer(Modifier.width(4.dp))
                        Text("Go ${state.selectedDistCm}cm", fontSize = 12.sp, fontWeight = FontWeight.Bold)
                    }
                }

                // Utility Row: Read Angle, Zero Map, Set ToF Stop, Calibrate
                Row(
                    modifier = Modifier.fillMaxWidth(),
                    horizontalArrangement = Arrangement.spacedBy(6.dp),
                ) {
                    OutlinedButton(
                        onClick = onProbe,
                        enabled = enabled,
                        modifier = Modifier.weight(1f).height(38.dp),
                        shape = RoundedCornerShape(10.dp),
                        contentPadding = PaddingValues(horizontal = 4.dp),
                    ) {
                        Icon(Icons.Rounded.Explore, contentDescription = null, modifier = Modifier.size(14.dp))
                        Spacer(Modifier.width(3.dp))
                        Text("Angle", fontSize = 11.sp, maxLines = 1)
                    }

                    OutlinedButton(
                        onClick = onZeroMap,
                        modifier = Modifier.weight(1f).height(38.dp),
                        shape = RoundedCornerShape(10.dp),
                        contentPadding = PaddingValues(horizontal = 4.dp),
                    ) {
                        Icon(Icons.Rounded.MyLocation, contentDescription = null, modifier = Modifier.size(14.dp))
                        Spacer(Modifier.width(3.dp))
                        Text("Zero", fontSize = 11.sp, maxLines = 1)
                    }

                    OutlinedButton(
                        onClick = onCalibrateTofStop,
                        enabled = rcEnabled,
                        modifier = Modifier.weight(1f).height(38.dp),
                        shape = RoundedCornerShape(10.dp),
                        contentPadding = PaddingValues(horizontal = 4.dp),
                        border = BorderStroke(1.dp, if (rcEnabled) Color(0xFF38BDF8) else Color(0xFF334155)),
                    ) {
                        Icon(
                            imageVector = Icons.Rounded.Shield,
                            contentDescription = "Set ToF Stop",
                            tint = if (rcEnabled) Color(0xFF38BDF8) else Color(0xFF475569),
                            modifier = Modifier.size(14.dp),
                        )
                        Spacer(Modifier.width(3.dp))
                        Text(
                            text = "SetToF",
                            fontSize = 11.sp,
                            fontWeight = FontWeight.Bold,
                            color = if (rcEnabled) Color(0xFF38BDF8) else Color(0xFF475569),
                            maxLines = 1,
                        )
                    }

                    OutlinedButton(
                        onClick = onCalibrate,
                        enabled = rcEnabled,
                        modifier = Modifier.weight(1f).height(38.dp),
                        shape = RoundedCornerShape(10.dp),
                        contentPadding = PaddingValues(horizontal = 4.dp),
                        border = BorderStroke(1.dp, if (rcEnabled) Color(0xFFF59E0B) else Color(0xFF334155)),
                    ) {
                        Icon(
                            imageVector = Icons.Rounded.Tune,
                            contentDescription = "Calibrate",
                            tint = if (rcEnabled) Color(0xFFF59E0B) else Color(0xFF475569),
                            modifier = Modifier.size(14.dp),
                        )
                        Spacer(Modifier.width(3.dp))
                        Text(
                            text = "CAL",
                            fontSize = 11.sp,
                            fontWeight = FontWeight.Bold,
                            color = if (rcEnabled) Color(0xFFF59E0B) else Color(0xFF475569),
                            maxLines = 1,
                        )
                    }
                }
            } else {
                // TAB 2: Project 10 Demo Operations (Pads 1-7, 45s Pad 8 Timer, Intercept Launch, BL Exit)
                Project10DeckTab(
                    state = state,
                    enabled = enabled,
                    rcEnabled = rcEnabled,
                    blCommandPreview = blCommandPreview,
                    onArrivedPad = onArrivedPad,
                    onClearPad = onClearPad,
                    onTogglePad8Timer = onTogglePad8Timer,
                    onToggleTofGuard = onToggleTofGuard,
                    onCalibrateTofStop = onCalibrateTofStop,
                    onSetBlApproachSide = onSetBlApproachSide,
                    onSetBlApproachDeg = onSetBlApproachDeg,
                    onSetBlLineTurnDir = onSetBlLineTurnDir,
                    onSetBlBlankMode = onSetBlBlankMode,
                    onSendBlIntercept = onSendBlIntercept,
                    onSendBlExit = onSendBlExit,
                    onStop = onStop,
                    onCourseReset = onCourseReset,
                    onIrCalStep = onIrCalStep,
                )
            }
        }
    }
}

@Composable
private fun Project10DeckTab(
    state: ControllerUiState,
    enabled: Boolean,
    rcEnabled: Boolean,
    blCommandPreview: String,
    onArrivedPad: (Int) -> Unit,
    onClearPad: () -> Unit,
    onTogglePad8Timer: () -> Unit,
    onToggleTofGuard: () -> Unit,
    onCalibrateTofStop: () -> Unit,
    onSetBlApproachSide: (Int) -> Unit,
    onSetBlApproachDeg: (Int) -> Unit,
    onSetBlLineTurnDir: (Int) -> Unit,
    onSetBlBlankMode: (Int) -> Unit,
    onSendBlIntercept: () -> Unit,
    onSendBlExit: () -> Unit,
    onStop: () -> Unit,
    onCourseReset: () -> Unit,
    onIrCalStep: (Int) -> Unit,
) {
    val isBlActive = state.blStage in 1..6

    Column(
        modifier = Modifier
            .fillMaxWidth()
            .verticalScroll(rememberScrollState()),
        verticalArrangement = Arrangement.spacedBy(6.dp),
    ) {
        // Row 1: Pads 1..8 Arrival Grid + Clear + Reset
        Row(
            modifier = Modifier.fillMaxWidth(),
            horizontalArrangement = Arrangement.spacedBy(4.dp),
            verticalAlignment = Alignment.CenterVertically,
        ) {
            (1..8).forEach { pad ->
                val isArrived = state.arrivedPad == pad
                val isNext = state.nextPad == pad && !isArrived
                Button(
                    onClick = { onArrivedPad(pad) },
                    enabled = rcEnabled,
                    modifier = Modifier.weight(1f).height(34.dp),
                    shape = RoundedCornerShape(8.dp),
                    contentPadding = PaddingValues(0.dp),
                    border = if (isNext) BorderStroke(1.5.dp, Color(0xFF38BDF8)) else null,
                    colors = ButtonDefaults.buttonColors(
                        containerColor = if (isArrived) Color(0xFF16A34A) else Color(0xFF1E293B),
                    ),
                ) {
                    Text(
                        text = "$pad",
                        fontSize = 13.sp,
                        fontWeight = FontWeight.ExtraBold,
                        color = Color.White,
                    )
                }
            }
            OutlinedButton(
                onClick = onClearPad,
                enabled = rcEnabled && state.arrivedPad > 0,
                modifier = Modifier.height(34.dp),
                shape = RoundedCornerShape(8.dp),
                contentPadding = PaddingValues(horizontal = 8.dp, vertical = 0.dp),
            ) { Text("Clr", fontSize = 11.sp) }
            OutlinedButton(
                onClick = onCourseReset,
                modifier = Modifier.height(34.dp),
                shape = RoundedCornerShape(8.dp),
                contentPadding = PaddingValues(horizontal = 8.dp, vertical = 0.dp),
                border = BorderStroke(1.dp, Color(0xFF475569)),
            ) { Text("Rst", fontSize = 11.sp, color = Color(0xFFFCA5A5)) }
        }

        // Row 2: Approach Direction + Aim Turn Angle (Pad 8 alignment)
        Row(
            modifier = Modifier.fillMaxWidth().horizontalScroll(rememberScrollState()),
            horizontalArrangement = Arrangement.spacedBy(4.dp),
            verticalAlignment = Alignment.CenterVertically,
        ) {
            listOf("Straight", "Left", "Right").forEachIndexed { idx, label ->
                FilterChip(
                    selected = state.blApproachSide == idx,
                    onClick = { onSetBlApproachSide(idx) },
                    label = { Text(label, fontSize = 11.sp) },
                    colors = FilterChipDefaults.filterChipColors(
                        selectedContainerColor = Color(0xFF0284C7),
                        selectedLabelColor = Color.White,
                    ),
                )
            }
            listOf(30, 45, 60, 90).forEach { deg ->
                FilterChip(
                    selected = state.blApproachSide != 0 && state.blApproachDeg == deg,
                    enabled = state.blApproachSide != 0,
                    onClick = { onSetBlApproachDeg(deg) },
                    label = { Text("${deg}°", fontSize = 11.sp) },
                )
            }
        }

        // Row 3: Line Turn Dir (Auto/Right/Left) + Blanking Preset + Pad-8 45s Timer + ToF Toggle
        Row(
            modifier = Modifier.fillMaxWidth().horizontalScroll(rememberScrollState()),
            horizontalArrangement = Arrangement.spacedBy(4.dp),
            verticalAlignment = Alignment.CenterVertically,
        ) {
            listOf("Auto", "Right (CW)", "Left (CCW)").forEachIndexed { idx, label ->
                FilterChip(
                    selected = state.blLineTurnDir == idx,
                    onClick = { onSetBlLineTurnDir(idx) },
                    label = { Text(label, fontSize = 11.sp) },
                    colors = FilterChipDefaults.filterChipColors(
                        selectedContainerColor = Color(0xFF15803D),
                        selectedLabelColor = Color.White,
                    ),
                )
            }
            listOf(1 to "Pad8 35cm", 0 to "Lab 0cm", 2 to "Far 50cm").forEach { (mode, label) ->
                FilterChip(
                    selected = state.blBlankMode == mode,
                    onClick = { onSetBlBlankMode(mode) },
                    label = { Text(label, fontSize = 11.sp) },
                    colors = FilterChipDefaults.filterChipColors(
                        selectedContainerColor = Color(0xFFD97706),
                        selectedLabelColor = Color.White,
                    ),
                )
            }
            OutlinedButton(
                onClick = onToggleTofGuard,
                enabled = enabled,
                modifier = Modifier.height(32.dp),
                contentPadding = PaddingValues(horizontal = 8.dp, vertical = 0.dp),
            ) {
                Text(
                    text = if (state.tofGuardEnabled) "TOF ${state.tofStopMm}mm" else "TOF OFF",
                    fontSize = 11.sp,
                    color = if (state.tofGuardEnabled) Color(0xFF38BDF8) else Color(0xFFF59E0B),
                )
            }
            OutlinedButton(
                onClick = onCalibrateTofStop,
                enabled = rcEnabled,
                modifier = Modifier.height(32.dp),
                contentPadding = PaddingValues(horizontal = 8.dp, vertical = 0.dp),
                border = BorderStroke(1.dp, if (rcEnabled) Color(0xFF38BDF8) else Color(0xFF334155)),
            ) {
                Text(
                    text = "SetToF",
                    fontSize = 11.sp,
                    fontWeight = FontWeight.Bold,
                    color = if (rcEnabled) Color(0xFF38BDF8) else Color(0xFF475569),
                )
            }
        }

        // Row 3b: Wireless IR Calibration (works remotely from Band 0 without touching SW1/SW2)
        Row(
            modifier = Modifier.fillMaxWidth().horizontalScroll(rememberScrollState()),
            horizontalArrangement = Arrangement.spacedBy(4.dp),
            verticalAlignment = Alignment.CenterVertically,
        ) {
            StatusPill(
                text = "IR ${state.irLeft ?: "--"}/${state.irRight ?: "--"}",
                color = if (state.irCalibrated) Color(0xFF14532D) else Color(0xFF1E293B),
            )
            listOf(
                0 to "LED",
                1 to "1.Amb",
                2 to "2.Wht",
                3 to "3.Blk",
                4 to "Rst",
            ).forEach { (step, label) ->
                OutlinedButton(
                    onClick = { onIrCalStep(step) },
                    enabled = rcEnabled,
                    modifier = Modifier.height(30.dp),
                    shape = RoundedCornerShape(8.dp),
                    contentPadding = PaddingValues(horizontal = 8.dp, vertical = 0.dp),
                    border = BorderStroke(
                        1.dp,
                        when {
                            !rcEnabled -> Color(0xFF334155)
                            step in 1..3 -> Color(0xFF22C55E)
                            step == 0 -> Color(0xFF38BDF8)
                            else -> Color(0xFF64748B)
                        },
                    ),
                ) {
                    Text(
                        text = label,
                        fontSize = 10.sp,
                        fontWeight = FontWeight.Bold,
                        color = if (rcEnabled) Color.White else Color(0xFF475569),
                    )
                }
            }
        }

        // Row 4: Pad-8 45s Timer + Launch BL Start + BL Exit + Emergency Stop
        Row(
            modifier = Modifier.fillMaxWidth(),
            horizontalArrangement = Arrangement.spacedBy(6.dp),
            verticalAlignment = Alignment.CenterVertically,
        ) {
            val timerText = state.pad8TimerSec?.let { "${it}s" } ?: "45s"
            val timerUrgent = (state.pad8TimerSec ?: 45) <= 15
            OutlinedButton(
                onClick = onTogglePad8Timer,
                modifier = Modifier.width(66.dp).height(42.dp),
                shape = RoundedCornerShape(10.dp),
                contentPadding = PaddingValues(horizontal = 4.dp, vertical = 2.dp),
                border = BorderStroke(
                    1.dp,
                    when {
                        state.pad8TimerSec == null -> Color(0xFF475569)
                        timerUrgent -> Color(0xFFEF4444)
                        else -> Color(0xFFF59E0B)
                    },
                ),
            ) {
                Icon(
                    Icons.Rounded.Timer,
                    contentDescription = "Pad 8 Timer",
                    modifier = Modifier.size(14.dp),
                    tint = if (timerUrgent && state.pad8TimerSec != null) Color(0xFFFCA5A5) else Color(0xFFFCD34D),
                )
                Spacer(Modifier.width(2.dp))
                Text(
                    text = timerText,
                    fontSize = 11.sp,
                    fontWeight = FontWeight.Bold,
                    color = if (timerUrgent && state.pad8TimerSec != null) Color(0xFFFCA5A5) else Color.White,
                )
            }

            if (!isBlActive) {
                Button(
                    onClick = onSendBlIntercept,
                    enabled = enabled,
                    modifier = Modifier.weight(1f).height(42.dp),
                    shape = RoundedCornerShape(10.dp),
                    contentPadding = PaddingValues(horizontal = 8.dp),
                    colors = ButtonDefaults.buttonColors(containerColor = Color(0xFFD97706)),
                ) {
                    Icon(Icons.Rounded.PlayArrow, contentDescription = null, modifier = Modifier.size(18.dp))
                    Spacer(Modifier.width(4.dp))
                    Text(
                        text = "BL START (${blCommandPreview.removePrefix("^1234")})",
                        fontSize = 12.sp,
                        fontWeight = FontWeight.ExtraBold,
                        color = Color.White,
                        maxLines = 1,
                    )
                }
            } else {
                Button(
                    onClick = onSendBlExit,
                    enabled = enabled,
                    modifier = Modifier.weight(1f).height(42.dp),
                    shape = RoundedCornerShape(10.dp),
                    contentPadding = PaddingValues(horizontal = 8.dp),
                    colors = ButtonDefaults.buttonColors(
                        containerColor = if (state.blLaps >= 2) Color(0xFF16A34A) else Color(0xFF1E3A2F),
                    ),
                ) {
                    Text(
                        text = if (state.blLaps >= 2) "BL EXIT (2+ DONE!)" else "BL EXIT (${state.blLaps}/2)",
                        fontSize = 12.sp,
                        fontWeight = FontWeight.ExtraBold,
                        color = Color.White,
                    )
                }
            }

            Button(
                onClick = onStop,
                enabled = enabled,
                modifier = Modifier.width(74.dp).height(42.dp),
                shape = RoundedCornerShape(10.dp),
                contentPadding = PaddingValues(horizontal = 4.dp),
                colors = ButtonDefaults.buttonColors(
                    containerColor = Color(0xFFDC2626),
                    disabledContainerColor = Color(0xFF451A1A),
                ),
            ) {
                Text("STOP", fontSize = 12.sp, fontWeight = FontWeight.ExtraBold, color = Color.White)
            }
        }
    }
}

@Composable
private fun SpinNudgeButton(
    label: String,
    enabled: Boolean,
    modifier: Modifier = Modifier,
    onPress: () -> Unit,
    onRelease: () -> Unit,
) {
    val haptics = LocalHapticFeedback.current
    var held by remember { mutableStateOf(false) }

    Box(
        contentAlignment = Alignment.Center,
        modifier = modifier
            .clip(RoundedCornerShape(10.dp))
            .background(
                when {
                    !enabled -> Color(0xFF151C24)
                    held -> Color(0xFF0284C7)
                    else -> Color(0xFF1E293B)
                }
            )
            .pointerInput(enabled) {
                if (!enabled) return@pointerInput
                awaitEachGesture {
                    val down = awaitFirstDown(requireUnconsumed = false)
                    held = true
                    haptics.performHapticFeedback(HapticFeedbackType.TextHandleMove)
                    onPress()
                    down.consume()
                    while (true) {
                        val event = awaitPointerEvent()
                        val change = event.changes.firstOrNull { it.id == down.id } ?: break
                        if (!change.pressed) {
                            change.consume()
                            break
                        }
                        change.consume()
                    }
                    held = false
                    onRelease()
                }
            },
    ) {
        Text(
            text = label,
            fontSize = 14.sp,
            fontWeight = FontWeight.Bold,
            color = if (enabled) Color.White else Color(0xFF475569),
        )
    }
}

@Composable
private fun ArcadePad(
    enabled: Boolean,
    lockedHint: String? = null,
    thrStep: Int,
    steerStep: Int,
    modifier: Modifier = Modifier,
    onVectorChange: (Int, Int) -> Unit,
    onRelease: () -> Unit,
) {
    val haptics = LocalHapticFeedback.current
    var dragOffset by remember { mutableStateOf<Offset?>(null) }

    Box(
        modifier = modifier
            .clip(RoundedCornerShape(16.dp))
            .background(if (enabled) Color(0xFF0B0F14) else Color(0xFF11161D))
            .pointerInput(enabled) {
                if (!enabled) return@pointerInput
                awaitEachGesture {
                    val down = awaitFirstDown(requireUnconsumed = false)
                    haptics.performHapticFeedback(HapticFeedbackType.LongPress)

                    fun dispatchAt(pos: Offset) {
                        val cx = size.width / 2f
                        val cy = size.height / 2f
                        val radius = max(1f, minOf(cx, cy) - 16.dp.toPx())
                        val dx = pos.x - cx
                        val dy = cy - pos.y
                        val dist = hypot(dx, dy)
                        val clampedDist = dist.coerceAtMost(radius)
                        val scale = if (dist > 0.001f) clampedDist / dist else 0f
                        val clampedDx = dx * scale
                        val clampedDy = dy * scale

                        val nx = clampedDx / radius
                        val ny = clampedDy / radius
                        val (qThr, qSteer) = RoverMapMath.quantizeArcadeStick(nx, ny)
                        dragOffset = Offset(x = cx + clampedDx, y = cy - clampedDy)
                        onVectorChange(qThr, qSteer)
                    }

                    dispatchAt(down.position)
                    down.consume()
                    while (true) {
                        val event = awaitPointerEvent()
                        val change = event.changes.firstOrNull { it.id == down.id } ?: break
                        if (!change.pressed) {
                            change.consume()
                            break
                        }
                        dispatchAt(change.position)
                        change.consume()
                    }
                    dragOffset = null
                    onRelease()
                }
            }
    ) {
        Canvas(modifier = Modifier.fillMaxSize()) {
            val cx = size.width / 2f
            val cy = size.height / 2f
            val radius = max(1f, minOf(cx, cy) - 16.dp.toPx())

            // Concentric step rings matching proportional levels 1..4
            for (ring in 1..3) {
                drawCircle(
                    color = Color(0xFF182230),
                    radius = radius * (ring / 4f),
                    center = Offset(cx, cy),
                    style = Stroke(width = 1.dp.toPx()),
                )
            }

            // Outer ring
            drawCircle(
                color = if (enabled) Color(0xFF263040) else Color(0xFF1B222C),
                radius = radius,
                center = Offset(cx, cy),
                style = Stroke(width = 2.dp.toPx()),
            )

            // Sticky straight-lock vertical corridor highlight
            val lockHalfW = radius * 0.16f
            drawLine(Color(0x2238BDF8), Offset(cx - lockHalfW, cy - radius), Offset(cx - lockHalfW, cy + radius), strokeWidth = 1.dp.toPx())
            drawLine(Color(0x2238BDF8), Offset(cx + lockHalfW, cy - radius), Offset(cx + lockHalfW, cy + radius), strokeWidth = 1.dp.toPx())

            drawLine(Color(0xFF1E293B), Offset(cx - radius, cy), Offset(cx + radius, cy), strokeWidth = 1.5.dp.toPx())
            drawLine(Color(0xFF1E293B), Offset(cx, cy - radius), Offset(cx, cy + radius), strokeWidth = 1.5.dp.toPx())

            val knob = dragOffset ?: Offset(cx, cy)
            val knobColor = when {
                !enabled -> Color(0xFF334155)
                thrStep != 0 && steerStep == 0 -> Color(0xFF22C55E) // IMU straight lock
                thrStep == 0 && steerStep != 0 -> Color(0xFFF59E0B) // Pure spin
                thrStep != 0 || steerStep != 0 -> Color(0xFF38BDF8) // Smooth curve arc
                else -> Color(0xFF0284C7)
            }
            if (dragOffset != null) {
                drawLine(knobColor.copy(alpha = 0.7f), Offset(cx, cy), knob, strokeWidth = 4.dp.toPx(), cap = StrokeCap.Round)
            }
            drawCircle(color = knobColor, radius = 20.dp.toPx(), center = knob)
        }

        val modeText = when {
            lockedHint != null -> lockedHint
            !enabled -> "CONNECT TO DRIVE"
            thrStep == 0 && steerStep == 0 -> "CENTER: STRAIGHT LOCK • SIDES: SPIN"
            thrStep == 0 -> "SPIN ${if (steerStep < 0) "CCW" else "CW"} ×${kotlin.math.abs(steerStep)}"
            steerStep == 0 -> "${if (thrStep > 0) "FWD" else "REV"} LOCK ×${kotlin.math.abs(thrStep)}"
            else -> "${if (thrStep > 0) "FWD" else "REV"} ARC ${if (steerStep < 0) "L" else "R"} (T${kotlin.math.abs(thrStep)}/S${kotlin.math.abs(steerStep)})"
        }
        Text(
            text = modeText,
            fontFamily = FontFamily.Monospace,
            fontSize = 10.sp,
            color = Color(0xFF94A3B8),
            modifier = Modifier
                .align(Alignment.BottomCenter)
                .padding(bottom = 6.dp),
        )
    }
}
