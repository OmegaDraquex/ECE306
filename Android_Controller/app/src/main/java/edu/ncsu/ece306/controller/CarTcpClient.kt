package edu.ncsu.ece306.controller

import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.Job
import kotlinx.coroutines.asCoroutineDispatcher
import kotlinx.coroutines.isActive
import kotlinx.coroutines.launch
import kotlinx.coroutines.withContext
import java.io.BufferedReader
import java.io.InputStreamReader
import java.io.OutputStream
import java.net.InetSocketAddress
import java.net.Socket
import java.util.concurrent.Executors

data class MapPoint(
    val timeDs: Int,
    val xCm: Int,
    val yCm: Int,
    val headingDeg: Int,
    val event: Int,
)

data class CarTelemetry(
    val angleDeg: Int,
    val tofMm: Int,
    val vbatCentivolts: Int,
    val xCm: Int,
    val yCm: Int,
    val flags: Int,
    val blStage: Int = 0,
    val blLaps: Int = 0,
    val courseSecs: Int = 0,
    val arrivedPad: Int = 0,
    val tofStopMm: Int? = null,
    val irLeft: Int? = null,
    val irRight: Int? = null,
) {
    val isMoving: Boolean get() = (flags and 0x01) != 0
    val isStuck: Boolean get() = (flags and 0x02) != 0
    val isTurning: Boolean get() = (flags and 0x04) != 0
    val imuValid: Boolean get() = (flags and 0x08) != 0 && angleDeg >= 0
    val tofGuardEnabled: Boolean get() = (flags and 0x10) != 0
    val irCalibrated: Boolean get() = (flags and 0x20) != 0
    val isBlActive: Boolean get() = blStage in 1..6
}

class CarTcpClient {
    @Volatile
    private var socket: Socket? = null

    @Volatile
    private var output: OutputStream? = null

    private var readerJob: Job? = null
    private val sendLock = Any()
    private val txDispatcher = Executors.newSingleThreadExecutor { r ->
        Thread(r, "car-tcp-tx").apply { isDaemon = true }
    }.asCoroutineDispatcher()

    companion object {
        private val MAP_REGEX = Regex(
            """^#MAP,T=([0-9A-Fa-f]+),X=([+-]?[0-9A-Fa-f]+),Y=([+-]?[0-9A-Fa-f]+),H=([0-9A-Fa-f]+),EV=([0-9A-Fa-f]+)"""
        )
        private val TEL_REGEX = Regex(
            """#TEL\s+A=(-?\d+)\s+D=(-?\d+)\s+V=(-?\d+)\s+X=(-?\d+)\s+Y=(-?\d+)\s+F=(-?\d+)(?:\s+B=(\d+)\s+L=(\d+)\s+T=(\d+)\s+P=(\d+)(?:\s+S=(\d+))?(?:\s+IL=(\d+)\s+IR=(\d+))?)?"""
        )

        fun parseMapLine(line: String): MapPoint? {
            val match = MAP_REGEX.find(line.trim()) ?: return null
            return try {
                MapPoint(
                    timeDs = match.groupValues[1].toInt(16),
                    xCm = parseSignedHex(match.groupValues[2]),
                    yCm = parseSignedHex(match.groupValues[3]),
                    headingDeg = match.groupValues[4].toInt(16) % 360,
                    event = match.groupValues[5].toInt(16),
                )
            } catch (_: Exception) {
                null
            }
        }

        fun parseTelemetryLine(line: String): CarTelemetry? {
            val match = TEL_REGEX.find(line.trim()) ?: return null
            return try {
                CarTelemetry(
                    angleDeg = match.groupValues[1].toInt(),
                    tofMm = match.groupValues[2].toInt(),
                    vbatCentivolts = match.groupValues[3].toInt(),
                    xCm = match.groupValues[4].toInt(),
                    yCm = match.groupValues[5].toInt(),
                    flags = match.groupValues[6].toInt(),
                    blStage = match.groupValues[7].toIntOrNull() ?: 0,
                    blLaps = match.groupValues[8].toIntOrNull() ?: 0,
                    courseSecs = match.groupValues[9].toIntOrNull() ?: 0,
                    arrivedPad = match.groupValues[10].toIntOrNull() ?: 0,
                    tofStopMm = match.groupValues.getOrNull(11)?.toIntOrNull(),
                    irLeft = match.groupValues.getOrNull(12)?.toIntOrNull(),
                    irRight = match.groupValues.getOrNull(13)?.toIntOrNull(),
                )
            } catch (_: Exception) {
                null
            }
        }

        private fun parseSignedHex(token: String): Int {
            val neg = token.startsWith("-")
            val mag = token.trimStart('+', '-').toInt(16)
            return if (neg) -mag else mag
        }
    }

    val isConnected: Boolean
        get() = socket?.let { it.isConnected && !it.isClosed } == true

    suspend fun connect(
        ip: String,
        port: Int,
        scope: CoroutineScope,
        onLine: (String) -> Unit,
        onMapPoint: (MapPoint) -> Unit,
        onTelemetry: (CarTelemetry) -> Unit,
        onDisconnected: (String?) -> Unit,
    ): Result<Unit> = withContext(Dispatchers.IO) {
        disconnect()
        runCatching {
            val s = Socket()
            s.tcpNoDelay = true
            s.keepAlive = true
            s.connect(InetSocketAddress(ip.trim(), port), 3500)
            socket = s
            output = s.getOutputStream()

            readerJob = scope.launch(Dispatchers.IO) {
                var reason: String? = null
                try {
                    BufferedReader(InputStreamReader(s.getInputStream())).use { reader ->
                        while (isActive) {
                            val raw = reader.readLine() ?: break
                            val text = raw.trim()
                            if (text.isEmpty()) continue
                            val tel = parseTelemetryLine(text)
                            if (tel != null) {
                                onTelemetry(tel)
                            } else {
                                val pt = parseMapLine(text)
                                if (pt != null) {
                                    onMapPoint(pt)
                                }
                            }
                            onLine(text)
                        }
                    }
                } catch (e: Exception) {
                    reason = if (s.isClosed) null else (e.message ?: e.javaClass.simpleName)
                } finally {
                    closeSocketQuietly()
                    onDisconnected(reason)
                }
            }
        }
    }

    suspend fun sendCommand(cmd: String): Boolean = sendCommandIf(cmd) { true }

    suspend fun sendCommandIf(cmd: String, guard: () -> Boolean): Boolean = withContext(txDispatcher) {
        if (!guard()) return@withContext false
        synchronized(sendLock) {
            if (!guard()) return@withContext false
            val out = output ?: return@withContext false
            return@withContext try {
                val wire = if (cmd.endsWith("\r\n")) cmd else "$cmd\r\n"
                out.write(wire.toByteArray(Charsets.US_ASCII))
                out.flush()
                true
            } catch (_: Exception) {
                closeSocketQuietly()
                false
            }
        }
    }

    fun disconnect() {
        readerJob?.cancel()
        readerJob = null
        closeSocketQuietly()
    }

    private fun closeSocketQuietly() {
        synchronized(sendLock) {
            try {
                output?.close()
            } catch (_: Exception) {
            }
            output = null
            try {
                socket?.close()
            } catch (_: Exception) {
            }
            socket = null
        }
    }
}
