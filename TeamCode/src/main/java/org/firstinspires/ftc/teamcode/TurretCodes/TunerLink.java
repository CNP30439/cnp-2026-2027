package org.firstinspires.ftc.teamcode.TurretCodes;

import com.qualcomm.robotcore.util.ElapsedTime;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileInputStream;
import java.io.FileWriter;
import java.io.IOException;
import java.io.InputStream;
import java.io.OutputStream;
import java.net.InetSocketAddress;
import java.net.ServerSocket;
import java.net.Socket;
import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.List;
import java.util.Locale;
import java.util.concurrent.ArrayBlockingQueue;
import java.util.concurrent.BlockingQueue;
import java.util.concurrent.CopyOnWriteArrayList;
import java.util.concurrent.TimeUnit;

// ═══════════════════════════════════════════════════════════════════════════════
// TunerLink.java — records everything the Shooter Tuner does, and shows it live on a laptop.
//
// 1. LOG FILE on the Control Hub, always (no Wi-Fi needed): /sdcard/FIRST/shooter-logs/tuner_<date>_<time>.csv
//    One file per run. Copy them later with the "Shooter Sim Beta" app (Connect to robot -> Download robot
//    logs) or over USB:  adb pull /sdcard/FIRST/shooter-logs
// 2. LIVE VIEW over the robot's Wi-Fi: laptop on the robot network, "Shooter Sim Beta" -> Connect to robot.
//    Port 8765 on the Control Hub (192.168.43.1). Read only: the laptop cannot change anything on the robot.
//
// Line format (the same in the file and on the wire):
//   C,<column names>            S,<one sample per loop>      T,<screen lines, tab separated>
//   E,<time s>,<event text>     H,<version>,<log file name>
//   D,<extra column names>      names of optional extra values appended to the END of every S line (after loopMs).
//                               The Shooter Sim viewer reads only the COLUMNS above and ignores D and the extras.
// The OpMode thread only formats a line and drops it in a queue; a background thread does the disk and
// network work, so a slow laptop or a full queue never slows the robot loop (lines are dropped instead).
// ═══════════════════════════════════════════════════════════════════════════════
public final class TunerLink {

    public static final int PORT = 8765;
    public static final String COLUMNS =
            "t,target,vel,err,power,battery,ready,feeding,blocker,kicker,r2,l2,dist,kS,kV,kP,loopMs";
    private static final int MAX_VIEWERS = 4;
    private static final long MAX_LOG_BYTES = 50L * 1024 * 1024; // stop writing one run's file past this
    private static final double SCREEN_EVERY_S = 0.2;

    private final ElapsedTime clock = new ElapsedTime();
    private final BlockingQueue<String> queue = new ArrayBlockingQueue<>(20000);
    private final List<OutputStream> viewers = new CopyOnWriteArrayList<>();
    private final File dir;
    private final File logFile;
    private BufferedWriter log;               // null = could not open the log file
    private long logBytes = 0;
    private ServerSocket server;              // null = no live view (port busy)
    private final Thread writer, acceptor;
    private volatile boolean closed = false;
    private volatile String lastScreen = "T,";
    private volatile String extraHeader = ""; // "D,<names>\n" once extraColumns() is called
    private double lastScreenS = -1;
    private volatile int dropped = 0;

    public TunerLink() {
        dir = logDir();
        logFile = new File(dir, "tuner_" + new SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(new Date()) + ".csv");
        try {
            log = new BufferedWriter(new FileWriter(logFile));
        } catch (IOException e) {
            log = null;
        }
        try {
            server = new ServerSocket();
            server.setReuseAddress(true); // before bind: the next run can reopen the port right away
            server.bind(new InetSocketAddress(PORT));
        } catch (IOException e) {
            if (server != null) try { server.close(); } catch (IOException ignored) { }
            server = null;
        }
        queue.offer("H,1," + logFile.getName());
        queue.offer("C," + COLUMNS);
        writer = new Thread(this::writeLoop, "TunerLink-writer");
        writer.setDaemon(true);
        writer.start();
        acceptor = new Thread(this::acceptLoop, "TunerLink-accept");
        acceptor.setDaemon(true);
        if (server != null) acceptor.start();
    }

    /** /sdcard/FIRST/shooter-logs on the robot; a temp folder when run on a PC (Shooter Sim). */
    public static File logDir() {
        File first = new File("/sdcard/FIRST");
        File d = first.isDirectory() ? new File(first, "shooter-logs")
                : new File(System.getProperty("java.io.tmpdir"), "shooter-logs");
        //noinspection ResultOfMethodCallIgnored
        d.mkdirs();
        return d;
    }

    /** Seconds since this run started. */
    public double t() { return clock.seconds(); }

    /** Names the extra values passed to sample(..., extra). Call once, before the first sample. */
    public void extraColumns(String names) {
        extraHeader = "D," + names + "\n";
        offer("D," + names);
    }

    /** One line per loop. Booleans go out as 0/1. dist = -1 when not read. extra = values named by extraColumns(). */
    public void sample(double target, double vel, double err, double power, double battery, boolean ready,
                       boolean feeding, boolean blocker, boolean kicker, boolean r2, boolean l2, double dist,
                       double kS, double kV, double kP, double loopMs, double... extra) {
        StringBuilder sb = new StringBuilder(String.format(Locale.US,
                "S,%.3f,%.0f,%.1f,%.1f,%.4f,%.2f,%d,%d,%d,%d,%d,%d,%.2f,%.4f,%.6f,%.5f,%.1f",
                t(), target, vel, err, power, battery, b(ready), b(feeding), b(blocker), b(kicker), b(r2), b(l2), dist,
                kS, kV, kP, loopMs));
        for (double v : extra) {
            sb.append(',');
            if (v == Math.rint(v) && Math.abs(v) < 1e15) sb.append((long) v); // counts, codes, flags
            else sb.append(String.format(Locale.US, "%.3f", v));
        }
        offer(sb.toString());
    }

    /** What the Driver Hub shows. Sent at most every SCREEN_EVERY_S. */
    public void screen(List<String> lines) {
        double now = t();
        if (lastScreenS >= 0 && now - lastScreenS < SCREEN_EVERY_S) return;
        lastScreenS = now;
        StringBuilder sb = new StringBuilder("T,");
        for (int i = 0; i < lines.size(); i++) {
            if (i > 0) sb.append('\t');
            sb.append(lines.get(i).replace('\t', ' ').replace("\r", "").replace('\n', '\t'));
        }
        lastScreen = sb.toString();
        offer(lastScreen);
    }

    /** Something that happened (a ball, a burst, a gain change). */
    public void event(String text) {
        offer(String.format(Locale.US, "E,%.3f,%s", t(), text.replace('\n', ' ').replace('\r', ' ')));
    }

    /** One line for the Driver Hub screen. */
    public String status() {
        String live = server == null ? "live view OFF (port " + PORT + " busy)"
                : "live view on port " + PORT + ", " + viewers.size() + " laptop(s)";
        return (log == null ? "LOG FILE FAILED" : "log " + logFile.getName()) + " | " + live
                + (dropped > 0 ? " | " + dropped + " lines dropped" : "");
    }

    /** Ends the run: flushes the log, closes the port so the next run can open it. */
    public void close() {
        if (closed) return;
        closed = true;
        try { if (server != null) server.close(); } catch (IOException ignored) { }
        try { writer.join(1000); } catch (InterruptedException ignored) { }
    }

    // ── background ──
    private void offer(String line) {
        if (!closed && !queue.offer(line)) dropped++;
    }

    private static int b(boolean x) { return x ? 1 : 0; }

    private void writeLoop() {
        ElapsedTime flushTimer = new ElapsedTime();
        try {
            while (!closed || !queue.isEmpty()) {
                String line = queue.poll(100, TimeUnit.MILLISECONDS);
                if (line != null) {
                    if (log != null && logBytes < MAX_LOG_BYTES) {
                        try { log.write(line); log.write('\n'); logBytes += line.length() + 1; } catch (IOException e) { log = null; }
                    }
                    byte[] bytes = (line + "\n").getBytes("UTF-8");
                    for (OutputStream v : viewers) {
                        try {
                            synchronized (v) { v.write(bytes); }
                        } catch (IOException e) {
                            viewers.remove(v);
                            try { v.close(); } catch (IOException ignored) { }
                        }
                    }
                }
                if (flushTimer.seconds() > 1) {
                    flushTimer.reset();
                    if (log != null) try { log.flush(); } catch (IOException e) { log = null; }
                    for (OutputStream v : viewers) try { synchronized (v) { v.flush(); } } catch (IOException ignored) { }
                }
            }
        } catch (InterruptedException | IOException ignored) {
        } finally {
            if (log != null) try { log.close(); } catch (IOException ignored) { }
            for (OutputStream v : viewers) try { v.close(); } catch (IOException ignored) { }
            viewers.clear();
        }
    }

    private void acceptLoop() {
        while (!closed) {
            try {
                final Socket s = server.accept();
                Thread h = new Thread(() -> handle(s), "TunerLink-client");
                h.setDaemon(true);
                h.start();
            } catch (IOException e) {
                if (closed) return;
            }
        }
    }

    /** First line from the laptop: STREAM, LIST or GET <file name>. */
    private void handle(Socket s) {
        try {
            s.setSoTimeout(5000);
            String cmd = readLine(s.getInputStream());
            OutputStream out = s.getOutputStream();
            if ("STREAM".equals(cmd)) {
                if (viewers.size() >= MAX_VIEWERS) { out.write("ERR,too many viewers\n".getBytes("UTF-8")); s.close(); return; }
                s.setSoTimeout(0);
                s.setTcpNoDelay(true);
                synchronized (out) {
                    out.write(("H,1," + logFile.getName() + "\nC," + COLUMNS + "\n" + extraHeader + lastScreen + "\n")
                            .getBytes("UTF-8"));
                    out.flush();
                }
                viewers.add(out);
                return; // the writer thread sends from now on
            }
            if ("LIST".equals(cmd)) {
                StringBuilder sb = new StringBuilder();
                File[] files = dir.listFiles();
                if (files != null) for (File f : files) {
                    if (f.isFile() && f.getName().endsWith(".csv")) sb.append(f.getName()).append(',').append(f.length()).append('\n');
                }
                out.write(sb.toString().getBytes("UTF-8"));
            } else if (cmd != null && cmd.startsWith("GET ")) {
                String name = cmd.substring(4).trim();
                File f = new File(dir, name);
                // Only plain file names from this folder: no paths, nothing else on the robot.
                if (name.matches("[A-Za-z0-9_.-]+\\.csv") && f.isFile()) {
                    try (InputStream in = new FileInputStream(f)) {
                        byte[] buf = new byte[16384];
                        int n;
                        while ((n = in.read(buf)) > 0) out.write(buf, 0, n);
                    }
                } else {
                    out.write("ERR,no such log\n".getBytes("UTF-8"));
                }
            } else {
                out.write("ERR,unknown command\n".getBytes("UTF-8"));
            }
            out.flush();
            s.close();
        } catch (IOException e) {
            try { s.close(); } catch (IOException ignored) { }
        }
    }

    private static String readLine(InputStream in) throws IOException {
        StringBuilder sb = new StringBuilder();
        int c;
        while ((c = in.read()) >= 0 && c != '\n') {
            if (c != '\r') sb.append((char) c);
            if (sb.length() > 200) break;
        }
        return c < 0 && sb.length() == 0 ? null : sb.toString();
    }
}
