package org.firstinspires.ftc.teamcode.helpers

import java.io.BufferedWriter
import java.io.File
import java.io.FileOutputStream
import java.text.SimpleDateFormat
import java.util.Locale
import java.util.concurrent.ArrayBlockingQueue
import java.util.concurrent.CountDownLatch
import java.util.concurrent.TimeUnit
import java.util.concurrent.atomic.AtomicInteger
import kotlin.concurrent.thread

/** Rotating log in /sdcard/logs written by a daemon thread. log() never blocks: on a full queue the line is dropped and counted in a WARN entry written at the gap. */
object FileLogger {
    private const val MAX_FILE_SIZE = 5L * 1024 * 1024
    private const val NUM_FILES = 3
    private const val MAX_WAIT_MS = 500L

    enum class LogLevel { DEBUG, INFO, WARN, ERROR }

    private val dir =
        File("/sdcard/logs").takeIf { it.isDirectory || it.mkdirs() }
            ?: File(System.getProperty("java.io.tmpdir"), "ftc_logs").apply { mkdirs() }
    private val queue = ArrayBlockingQueue<Runnable>(8192)
    private val dropped = AtomicInteger()

    // Writer-thread only.
    private val formatter = SimpleDateFormat("yyyy-MM-dd HH:mm:ss:SSS", Locale.US)
    private var out: BufferedWriter? = null
    private var size = 0L
    private var unflushed = 0

    init {
        thread(isDaemon = true, name = "FileLogger") {
            while (true) {
                try {
                    queue.take().run()
                    if (queue.isEmpty()) settle()
                } catch (e: Exception) {
                    discardWriter()
                }
            }
        }
    }

    fun log(level: LogLevel, tag: String, message: String) {
        val time = System.currentTimeMillis()
        val missed = dropped.getAndSet(0)
        val accepted =
            queue.offer {
                append(dropWarning(time, missed) + format(time, level, tag, message), missed + 1)
            }
        if (!accepted) dropped.addAndGet(missed + 1)
    }

    fun debug(tag: String, message: String) = log(LogLevel.DEBUG, tag, message)

    fun info(tag: String, message: String) = log(LogLevel.INFO, tag, message)

    fun warn(tag: String, message: String) = log(LogLevel.WARN, tag, message)

 
    /** Blocks the caller (≤ 500 ms) until lines logged before this call reach the OS; no fsync. On timeout the writer still finishes them. */
    fun flush() = onWriter { settle() }

    fun clearLogs() =
        onWriter {
            runCatching { close() }
            unflushed = 0
            repeat(NUM_FILES) { file(it).delete() }
        }

    private fun onWriter(action: () -> Unit) {
        val done = CountDownLatch(1)
        val deadline = System.nanoTime() + TimeUnit.MILLISECONDS.toNanos(MAX_WAIT_MS)
        try {
            if (queue.offer({ try { action() } finally { done.countDown() } }, MAX_WAIT_MS, TimeUnit.MILLISECONDS)) {
                done.await(deadline - System.nanoTime(), TimeUnit.NANOSECONDS)
            }
        } catch (e: InterruptedException) {
            Thread.currentThread().interrupt()
        }
    }

    private fun settle() {
        val missed = dropped.getAndSet(0)
        if (missed > 0) append(dropWarning(System.currentTimeMillis(), missed), missed)
        out?.flush()
        unflushed = 0
    }

    private fun dropWarning(time: Long, missed: Int) =
        if (missed > 0) format(time, LogLevel.WARN, "FileLogger", "dropped $missed lines") else ""

    private fun format(time: Long, level: LogLevel, tag: String, message: String) =
        "[${formatter.format(time)}] [$tag] [$level] $message\n"

    private fun append(text: String, lineCount: Int) {
        unflushed += lineCount
        (out ?: openWriter()).write(text)
        size += text.length
        if (size > MAX_FILE_SIZE) rotate()
    }

    private fun openWriter(): BufferedWriter {
        dir.mkdirs()
        val file = file(0)
        size = file.length()
        return FileOutputStream(file, true).bufferedWriter().also { out = it }
    }

    private fun rotate() {
        close()
        for (i in NUM_FILES - 2 downTo 0) {
            file(i + 1).delete()
            file(i).renameTo(file(i + 1))
        }
    }

    private fun file(index: Int) = File(dir, if (index == 0) "log.txt" else "log.$index.txt")

    /** Counts every unflushed line as dropped, including any that partially reached the file. */
    private fun discardWriter() {
        dropped.addAndGet(unflushed)
        unflushed = 0
        runCatching { close() }
    }

    private fun close() {
        try {
            out?.close()
        } finally {
            out = null
        }
        unflushed = 0
    }
}
