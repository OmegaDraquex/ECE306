package edu.ncsu.ece306.controller

import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.currentCoroutineContext
import kotlinx.coroutines.delay
import kotlinx.coroutines.isActive
import kotlinx.coroutines.withContext
import org.json.JSONObject
import java.io.BufferedReader
import java.io.InputStreamReader
import java.net.HttpURLConnection
import java.net.URL

data class NtfyAnnouncement(
    val id: String,
    val timestampSec: Long,
    val ssid: String,
    val ip: String,
    val port: Int,
    val battery: String,
    val rawMessage: String,
)

object NtfyClient {
    const val TOPIC = "ece306-car-8f3c91a4"
    private const val POLL_URL = "https://ntfy.sh/$TOPIC/json?poll=1&since=12h"
    private const val SSE_URL = "https://ntfy.sh/$TOPIC/sse?since=1m"

    // Matches "<SSID (may contain spaces)> <IPv4>:<port> V:<voltage>"
    private val PAYLOAD_REGEX = Regex(
        """^(.*?)\s+((?:\d{1,3}\.){3}\d{1,3}):(\d+)\s+V:([0-9.]+V)\s*$"""
    )
    private val IP_ONLY_REGEX = Regex("""((?:\d{1,3}\.){3}\d{1,3})""")

    fun parseAnnouncement(jsonLine: String): NtfyAnnouncement? {
        val trimmed = jsonLine.trim().removePrefix("data:").trim()
        if (!trimmed.startsWith("{")) return null
        return try {
            val obj = JSONObject(trimmed)
            if (obj.optString("event") != "message") return null
            val msg = obj.optString("message", "").trim()
            if (msg.isEmpty()) return null

            val id = obj.optString("id", "")
            val time = obj.optLong("time", 0L)
            val match = PAYLOAD_REGEX.find(msg)
            if (match != null) {
                val ssid = match.groupValues[1].trim().ifEmpty { "Unknown" }
                val ip = match.groupValues[2]
                val port = match.groupValues[3].toIntOrNull() ?: 8181
                val volt = match.groupValues[4]
                NtfyAnnouncement(id, time, ssid, ip, port, volt, msg)
            } else {
                val ipMatch = IP_ONLY_REGEX.find(msg) ?: return null
                NtfyAnnouncement(
                    id = id,
                    timestampSec = time,
                    ssid = "Wi-Fi",
                    ip = ipMatch.groupValues[1],
                    port = 8181,
                    battery = "--",
                    rawMessage = msg,
                )
            }
        } catch (_: Exception) {
            null
        }
    }

    suspend fun fetchLatest(): Result<NtfyAnnouncement?> = withContext(Dispatchers.IO) {
        runCatching {
            val conn = (URL(POLL_URL).openConnection() as HttpURLConnection).apply {
                connectTimeout = 5000
                readTimeout = 5000
                requestMethod = "GET"
            }
            try {
                var latest: NtfyAnnouncement? = null
                BufferedReader(InputStreamReader(conn.inputStream)).use { reader ->
                    var line: String?
                    while (reader.readLine().also { line = it } != null) {
                        val parsed = parseAnnouncement(line ?: continue)
                        if (parsed != null) {
                            latest = parsed
                        }
                    }
                }
                latest
            } finally {
                conn.disconnect()
            }
        }
    }

    suspend fun streamLive(
        onAnnouncement: (NtfyAnnouncement) -> Unit,
        onStatus: (String) -> Unit,
    ) = withContext(Dispatchers.IO) {
        while (currentCoroutineContext().isActive) {
            var conn: HttpURLConnection? = null
            try {
                conn = (URL(SSE_URL).openConnection() as HttpURLConnection).apply {
                    connectTimeout = 8000
                    readTimeout = 90_000
                    requestMethod = "GET"
                    setRequestProperty("Accept", "text/event-stream")
                }
                val code = conn.responseCode
                if (code in 200..299) {
                    onStatus("SSE live ($TOPIC)")
                    BufferedReader(InputStreamReader(conn.inputStream)).use { reader ->
                        while (currentCoroutineContext().isActive) {
                            val current = reader.readLine() ?: break
                            if (current.startsWith("data:") || current.startsWith("{")) {
                                parseAnnouncement(current)?.let(onAnnouncement)
                            }
                        }
                    }
                } else {
                    onStatus("SSE HTTP $code, retrying...")
                }
            } catch (e: Exception) {
                if (currentCoroutineContext().isActive) {
                    onStatus("SSE reconnecting (${e.javaClass.simpleName})")
                }
            } finally {
                try {
                    conn?.disconnect()
                } catch (_: Exception) {
                }
            }
            if (currentCoroutineContext().isActive) {
                delay(4000)
            }
        }
    }
}
