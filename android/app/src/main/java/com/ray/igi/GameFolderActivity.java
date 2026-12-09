package com.ray.igi;

import android.app.Activity;
import android.app.AlarmManager;
import android.app.AlertDialog;
import android.app.PendingIntent;
import android.content.Context;
import android.content.Intent;
import android.graphics.Color;
import android.os.Bundle;
import android.util.Log;
import android.view.Gravity;
import android.view.View;
import android.widget.Button;
import android.widget.LinearLayout;
import android.widget.ProgressBar;
import android.widget.TextView;

import java.io.BufferedReader;
import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.FileReader;
import java.io.FileWriter;
import java.io.InputStream;
import java.io.InputStreamReader;
import java.io.OutputStream;
import java.net.CookieHandler;
import java.net.CookieManager;
import java.net.CookiePolicy;
import java.net.HttpURLConnection;
import java.net.URL;
import java.util.ArrayList;
import java.util.Collections;
import java.util.Enumeration;
import java.util.List;
import java.util.Locale;
import java.util.regex.Matcher;
import java.util.regex.Pattern;
import java.util.zip.ZipEntry;
import java.util.zip.ZipFile;

/**
 * Launcher activity. On first launch (or if game data is missing/incomplete),
 * downloads game data from Google Drive, extracts it into the app's external files
 * directory as pc/, and starts the game. If interrupted or failed, a clean
 * download is performed on the next launch.
 */
public class GameFolderActivity extends Activity {
    private static final String TAG = "igi";
    private static final String DRIVE_FILE_ID = "1QndW-FGRkRo_2Z0jNNvGKKd0U9ebs_Pf";
    private static final String MARKER_FILE_NAME = "download_complete.txt";

    private TextView statusText;
    private ProgressBar progressBar;
    private Button retryButton;

    private boolean gameStarted = false;
    private boolean isWorking = false;
    private long downloadContentLength = 0;

    @Override
    protected void onCreate(Bundle savedInstanceState) {
        super.onCreate(savedInstanceState);
        buildUi();

        if (hasValidCopy()) {
            Log.i(TAG, "Valid game data found, starting game...");
            startGame();
            return;
        }

        // Clean up any stale or incomplete download/extraction attempts
        cleanupIncompleteData();

        // Start clean download and extraction
        startDownloadAndExtract();
    }

    /* ---------- UI ---------- */

    private void buildUi() {
        LinearLayout root = new LinearLayout(this);
        root.setOrientation(LinearLayout.VERTICAL);
        root.setGravity(Gravity.CENTER);
        root.setBackgroundColor(Color.BLACK);
        int pad = (int) (32 * getResources().getDisplayMetrics().density);
        root.setPadding(pad, pad, pad, pad);

        TextView title = new TextView(this);
        title.setText("Project I.G.I.");
        title.setTextColor(Color.WHITE);
        title.setTextSize(26);
        title.setGravity(Gravity.CENTER);
        root.addView(title);

        statusText = new TextView(this);
        statusText.setTextColor(Color.LTGRAY);
        statusText.setTextSize(16);
        statusText.setGravity(Gravity.CENTER);
        LinearLayout.LayoutParams statusParams = new LinearLayout.LayoutParams(
                LinearLayout.LayoutParams.MATCH_PARENT, LinearLayout.LayoutParams.WRAP_CONTENT);
        statusParams.topMargin = pad;
        statusParams.bottomMargin = pad;
        root.addView(statusText, statusParams);

        progressBar = new ProgressBar(this, null, android.R.attr.progressBarStyleHorizontal);
        progressBar.setMax(1000);
        progressBar.setProgress(0);
        root.addView(progressBar, new LinearLayout.LayoutParams(
                LinearLayout.LayoutParams.MATCH_PARENT, LinearLayout.LayoutParams.WRAP_CONTENT));

        retryButton = new Button(this);
        retryButton.setText("Retry Download");
        retryButton.setVisibility(View.GONE);
        retryButton.setOnClickListener(v -> {
            retryButton.setVisibility(View.GONE);
            cleanupIncompleteData();
            startDownloadAndExtract();
        });
        root.addView(retryButton);

        setContentView(root);
    }

    /* ---------- Validation + Cleanup ---------- */

    private File pcDir() {
        File external = getExternalFilesDir(null);
        return external != null ? new File(external, "pc") : new File("pc");
    }

    private boolean hasValidCopy() {
        File pc = pcDir();
        if (!pc.isDirectory()) return false;
        if (!new File(pc, MARKER_FILE_NAME).exists()) return false;
        if (!new File(pc, "IGI.exe").isFile()) return false;
        if (!new File(pc, "menusystem/mainmenu.qvm").isFile()) return false;
        if (!new File(pc, "menusystem/ingamemenu.qvm").isFile()) return false;
        return hasLanguageCopy(pc);
    }

    private boolean hasLanguageCopy(File pc) {
        File langDir = new File(pc, "language");
        File[] languages = langDir.listFiles();
        if (languages == null) return false;
        for (File language : languages) {
            if (language.isDirectory() && new File(language, "menusystem.res").isFile()) {
                return true;
            }
        }
        return false;
    }

    private void cleanupIncompleteData() {
        File external = getExternalFilesDir(null);
        if (external == null) return;
        deleteRecursively(new File(external, "gamedata.zip.tmp"));
        deleteRecursively(new File(external, "pc.downloading"));
        if (!hasValidCopy()) {
            deleteRecursively(new File(external, "pc"));
        }
    }

    private void deleteRecursively(File file) {
        if (file == null || !file.exists()) return;
        File[] children = file.listFiles();
        if (children != null) {
            for (File child : children) deleteRecursively(child);
        }
        file.delete();
    }

    /* ---------- Download + Extract ---------- */

    private void startDownloadAndExtract() {
        if (isWorking || gameStarted) return;
        isWorking = true;

        statusText.setText("Preparing to download game data...");
        progressBar.setIndeterminate(true);
        retryButton.setVisibility(View.GONE);

        new Thread(() -> {
            try {
                File external = getExternalFilesDir(null);
                if (external == null) {
                    throw new Exception("App storage is not available on this device.");
                }

                // Check available storage space (approx 650 MB needed for zip + extraction)
                long freeSpace = external.getUsableSpace();
                long requiredSpace = 650L * 1024 * 1024;
                if (freeSpace < requiredSpace) {
                    throw new Exception(String.format(Locale.US,
                            "Not enough storage space. Required: ~%d MB, Available: %d MB",
                            requiredSpace / (1024 * 1024), freeSpace / (1024 * 1024)));
                }

                // 1. Download
                File zipFile = new File(external, "gamedata.zip.tmp");
                downloadZipFile(zipFile);

                if (isFinishing() || isDestroyed()) return;

                // 2. Extract
                File tmpDir = new File(external, "pc.downloading");
                extractZipFile(zipFile, tmpDir);

                if (isFinishing() || isDestroyed()) return;

                // 3. Finalize
                runOnUiThread(() -> {
                    statusText.setText("Finishing installation...");
                    progressBar.setIndeterminate(true);
                });

                File pc = pcDir();
                deleteRecursively(pc);
                if (!tmpDir.renameTo(pc)) {
                    copyDirectory(tmpDir, pc);
                    deleteRecursively(tmpDir);
                }

                // Write completion marker
                File marker = new File(pc, MARKER_FILE_NAME);
                try (FileWriter writer = new FileWriter(marker)) {
                    writer.write("download_complete=true\n");
                }

                // Clean up zip archive
                deleteRecursively(zipFile);

                Log.i(TAG, "Game data download and extraction completed successfully.");
                isWorking = false;

                runOnUiThread(this::showRestartPrompt);

            } catch (final Exception e) {
                Log.e(TAG, "Download/extraction failed", e);
                isWorking = false;
                cleanupIncompleteData();

                runOnUiThread(() -> {
                    statusText.setText("Download failed: " + e.getMessage() + "\n\nPlease check your connection and try again.");
                    progressBar.setIndeterminate(false);
                    progressBar.setProgress(0);
                    retryButton.setVisibility(View.VISIBLE);
                });
            }
        }, "game-data-download").start();
    }

    private void downloadZipFile(File destFile) throws Exception {
        runOnUiThread(() -> statusText.setText("Connecting to server..."));

        deleteRecursively(destFile);

        try (InputStream in = openDownloadStream(DRIVE_FILE_ID);
             OutputStream out = new FileOutputStream(destFile)) {

            byte[] buffer = new byte[128 * 1024];
            int read;
            long downloadedBytes = 0;
            long lastUiUpdate = 0;
            long totalBytes = downloadContentLength > 0 ? downloadContentLength : 264175026L;

            while ((read = in.read(buffer)) != -1) {
                if (isFinishing() || isDestroyed()) {
                    throw new Exception("Download cancelled.");
                }
                out.write(buffer, 0, read);
                downloadedBytes += read;

                long now = System.currentTimeMillis();
                if (now - lastUiUpdate > 200) {
                    lastUiUpdate = now;
                    final long current = downloadedBytes;
                    final long total = totalBytes;
                    runOnUiThread(() -> {
                        int progress = (int) (1000 * current / Math.max(1, total));
                        progressBar.setIndeterminate(false);
                        progressBar.setProgress(Math.min(1000, progress));
                        statusText.setText(String.format(Locale.US,
                                "Downloading game data... %d%% (%d MB / %d MB)",
                                Math.min(100, 100 * current / Math.max(1, total)),
                                current / (1024 * 1024),
                                total / (1024 * 1024)));
                    });
                }
            }
            out.flush();
        }

        if (!destFile.exists() || destFile.length() < 1000) {
            throw new Exception("Downloaded file is incomplete or invalid.");
        }
    }

    private InputStream openDownloadStream(String fileId) throws Exception {
        CookieHandler.setDefault(new CookieManager(null, CookiePolicy.ACCEPT_ALL));

        String[] candidateUrls = new String[]{
                "https://drive.usercontent.google.com/download?id=" + fileId + "&export=download&confirm=t",
                "https://drive.google.com/uc?export=download&id=" + fileId + "&confirm=t"
        };

        Exception lastException = null;
        for (String urlStr : candidateUrls) {
            try {
                URL url = new URL(urlStr);
                HttpURLConnection conn = (HttpURLConnection) url.openConnection();
                conn.setRequestProperty("User-Agent", "Mozilla/5.0 (Windows NT 10.0; Win64; x64)");
                conn.setInstanceFollowRedirects(true);
                conn.setConnectTimeout(20000);
                conn.setReadTimeout(20000);

                int code = conn.getResponseCode();
                if (code == HttpURLConnection.HTTP_MOVED_TEMP || code == HttpURLConnection.HTTP_MOVED_PERM
                        || code == 307 || code == 308 || code == 303) {
                    String loc = conn.getHeaderField("Location");
                    if (loc != null) {
                        conn = (HttpURLConnection) new URL(loc).openConnection();
                        conn.setRequestProperty("User-Agent", "Mozilla/5.0 (Windows NT 10.0; Win64; x64)");
                        conn.setConnectTimeout(20000);
                        conn.setReadTimeout(20000);
                    }
                }

                String contentType = conn.getContentType();
                if (contentType != null && contentType.toLowerCase(Locale.ROOT).contains("text/html")) {
                    BufferedReader reader = new BufferedReader(new InputStreamReader(conn.getInputStream()));
                    StringBuilder sb = new StringBuilder();
                    String line;
                    while ((line = reader.readLine()) != null) {
                        sb.append(line);
                    }
                    conn.disconnect();

                    String html = sb.toString();
                    String confirmToken = null;
                    Matcher matcher = Pattern.compile("confirm=([0-9a-zA-Z_]+)").matcher(html);
                    if (matcher.find()) {
                        confirmToken = matcher.group(1);
                    }

                    String nextUrl;
                    if (confirmToken != null) {
                        nextUrl = "https://drive.usercontent.google.com/download?id=" + fileId
                                + "&export=download&confirm=" + confirmToken;
                    } else {
                        Matcher actionMatcher = Pattern.compile("action=\"([^\"]+)\"").matcher(html);
                        if (actionMatcher.find()) {
                            nextUrl = actionMatcher.group(1).replace("&amp;", "&");
                        } else {
                            continue;
                        }
                    }

                    conn = (HttpURLConnection) new URL(nextUrl).openConnection();
                    conn.setRequestProperty("User-Agent", "Mozilla/5.0 (Windows NT 10.0; Win64; x64)");
                    conn.setConnectTimeout(20000);
                    conn.setReadTimeout(20000);
                }

                long len = conn.getContentLengthLong();
                if (len <= 0) {
                    String lenHeader = conn.getHeaderField("Content-Length");
                    if (lenHeader != null) {
                        try {
                            len = Long.parseLong(lenHeader.trim());
                        } catch (Exception ignored) {
                        }
                    }
                }
                this.downloadContentLength = len;
                return conn.getInputStream();
            } catch (Exception e) {
                lastException = e;
            }
        }
        if (lastException != null) throw lastException;
        throw new Exception("Could not connect to Google Drive server.");
    }

    private void extractZipFile(File zipFile, File destDir) throws Exception {
        runOnUiThread(() -> {
            progressBar.setIndeterminate(true);
            statusText.setText("Extracting game data...");
        });

        deleteRecursively(destDir);
        if (!destDir.mkdirs()) {
            throw new Exception("Could not create directory for extracted files.");
        }

        try (ZipFile zf = new ZipFile(zipFile)) {
            int totalEntries = zf.size();
            int processed = 0;
            long lastUiUpdate = 0;

            Enumeration<? extends ZipEntry> entries = zf.entries();
            while (entries.hasMoreElements()) {
                if (isFinishing() || isDestroyed()) {
                    throw new Exception("Extraction cancelled.");
                }

                ZipEntry entry = entries.nextElement();
                processed++;

                if (entry.isDirectory()) continue;

                String name = entry.getName().replace('\\', '/');
                if (name.startsWith("Project IGI/")) {
                    name = name.substring("Project IGI/".length());
                } else if (name.startsWith("Project IGI\\")) {
                    name = name.substring("Project IGI\\".length());
                }

                if (name.trim().isEmpty()) continue;

                String relPath;
                if (name.equalsIgnoreCase("IGI.exe") || name.endsWith("/IGI.exe")) {
                    relPath = "IGI.exe";
                } else {
                    relPath = name.toLowerCase(Locale.ROOT);
                }

                File file = new File(destDir, relPath);
                File parent = file.getParentFile();
                if (parent != null && !parent.exists() && !parent.mkdirs()) {
                    throw new Exception("Could not create parent folder for " + relPath);
                }

                try (InputStream in = zf.getInputStream(entry);
                     OutputStream out = new FileOutputStream(file)) {
                    byte[] buffer = new byte[64 * 1024];
                    int read;
                    while ((read = in.read(buffer)) != -1) {
                        out.write(buffer, 0, read);
                    }
                }

                long now = System.currentTimeMillis();
                if (now - lastUiUpdate > 200) {
                    lastUiUpdate = now;
                    final int count = processed;
                    final int total = totalEntries;
                    runOnUiThread(() -> {
                        progressBar.setIndeterminate(false);
                        progressBar.setProgress(1000 * count / Math.max(1, total));
                        statusText.setText(String.format(Locale.US,
                                "Extracting game data... %d%%", 100 * count / Math.max(1, total)));
                    });
                }
            }
        }

        File exeFile = new File(destDir, "IGI.exe");
        if (!exeFile.isFile()) {
            throw new Exception("Extracted game data is missing IGI.exe.");
        }
    }

    private void copyDirectory(File source, File destination) throws Exception {
        if (source.isDirectory()) {
            if (!destination.exists() && !destination.mkdirs()) {
                throw new Exception("Could not create directory: " + destination.getAbsolutePath());
            }
            String[] children = source.list();
            if (children != null) {
                for (String child : children) {
                    copyDirectory(new File(source, child), new File(destination, child));
                }
            }
        } else {
            try (InputStream in = new FileInputStream(source);
                 OutputStream out = new FileOutputStream(destination)) {
                byte[] buf = new byte[64 * 1024];
                int len;
                while ((len = in.read(buf)) > 0) {
                    out.write(buf, 0, len);
                }
            }
        }
    }

    private void showRestartPrompt() {
        if (isFinishing() || isDestroyed()) return;
        new AlertDialog.Builder(this)
                .setTitle("Download Complete")
                .setMessage("Game data has been downloaded and extracted successfully. Tap OK to restart the app.")
                .setCancelable(false)
                .setPositiveButton("OK", (dialog, which) -> restartApp())
                .show();
    }

    private void restartApp() {
        try {
            Intent intent = getPackageManager().getLaunchIntentForPackage(getPackageName());
            if (intent != null) {
                intent.addFlags(Intent.FLAG_ACTIVITY_NEW_TASK | Intent.FLAG_ACTIVITY_CLEAR_TASK);
                PendingIntent pendingIntent = PendingIntent.getActivity(
                        this,
                        12345,
                        intent,
                        PendingIntent.FLAG_CANCEL_CURRENT | PendingIntent.FLAG_IMMUTABLE
                );
                AlarmManager mgr = (AlarmManager) getSystemService(Context.ALARM_SERVICE);
                if (mgr != null) {
                    mgr.set(AlarmManager.RTC, System.currentTimeMillis() + 500, pendingIntent);
                }
            }
        } catch (Exception e) {
            Log.e(TAG, "Error scheduling app restart", e);
        }

        finishAffinity();
        android.os.Process.killProcess(android.os.Process.myPid());
        System.exit(0);
    }

    private void startGame() {
        if (gameStarted) return;
        gameStarted = true;
        Log.i(TAG, "Starting game, data at " + pcDir().getAbsolutePath());
        startActivity(new Intent(this, MainActivity.class));
        finish();
    }
}
