package com.ray.igi;

import android.app.Activity;
import android.content.Intent;
import android.content.SharedPreferences;
import android.database.Cursor;
import android.graphics.Color;
import android.net.Uri;
import android.os.Bundle;
import android.provider.DocumentsContract;
import android.util.Log;
import android.view.Gravity;
import android.view.View;
import android.widget.Button;
import android.widget.LinearLayout;
import android.widget.ProgressBar;
import android.widget.TextView;

import java.io.BufferedReader;
import java.io.File;
import java.io.FileOutputStream;
import java.io.FileReader;
import java.io.FileWriter;
import java.io.InputStream;
import java.io.OutputStream;
import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.Deque;
import java.util.List;
import java.util.Locale;

/**
 * Launcher activity. The game data is never bundled in the APK: on first
 * launch the user picks their own game folder with the system folder picker
 * (SAF), the folder is validated and copied into the app's external files
 * directory as pc/ (the location native code already loads from), and later
 * launches go straight to the game. Long-press the app icon and choose
 * "Change game folder" to pick a different folder.
 */
public class GameFolderActivity extends Activity {
    private static final String TAG = "igi";
    private static final int REQUEST_PICK_FOLDER = 1001;
    private static final String PREFS = "game_folder";
    private static final String KEY_URI = "tree_uri";
    private static final String KEY_FINGERPRINT = "fingerprint";
    private static final String KEY_COPY_VERSION = "copy_version";
    private static final int COPY_VERSION = 2; // 2: lower-case copy + qvm/language validation
    private static final String MARKER_NAME = "game_folder_copy.txt";
    public static final String EXTRA_CHANGE = "change_game_folder";

    private TextView statusText;
    private ProgressBar progressBar;
    private Button pickButton;
    private Button startButton;
    private boolean pickerLaunched;
    private boolean busy;
    private boolean gameStarted;
    private boolean changeMode;

    @Override
    protected void onCreate(Bundle savedInstanceState) {
        super.onCreate(savedInstanceState);
        Object extra = getIntent() != null ? getIntent().getExtras() != null
                ? getIntent().getExtras().get(EXTRA_CHANGE) : null : null;
        changeMode = Boolean.TRUE.equals(extra) || "true".equals(String.valueOf(extra));

        buildUi();

        if (!changeMode && hasValidCopy()) {
            Log.i(TAG, "game folder: using existing copy at " + pcDir().getAbsolutePath());
            startGame();
            return;
        }

        if (!changeMode) {
            String savedUri = prefs().getString(KEY_URI, null);
            if (savedUri != null) {
                // Copy missing or stale but the folder permission is kept:
                // re-copy from the picked folder without bothering the user.
                Log.i(TAG, "game folder: copy missing/stale, re-copying from picked folder");
                validateAndCopy(Uri.parse(savedUri), false);
                return;
            }
        }

        showIdle(changeMode && hasValidCopy()
                ? "Pick a different game folder, or start the game with the current one."
                : "Select the folder that contains IGI.exe (or the folder that contains pc/IGI.exe). "
                        + "It will be copied into the app's storage; the game files are not part of the APK.");
        launchPicker();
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
        title.setTextSize(24);
        title.setGravity(Gravity.CENTER);
        root.addView(title);

        statusText = new TextView(this);
        statusText.setTextColor(Color.LTGRAY);
        statusText.setTextSize(16);
        statusText.setGravity(Gravity.CENTER);
        LinearLayout.LayoutParams statusParams = new LinearLayout.LayoutParams(
                LinearLayout.LayoutParams.MATCH_PARENT, LinearLayout.LayoutParams.WRAP_CONTENT);
        statusParams.topMargin = pad / 2;
        statusParams.bottomMargin = pad / 2;
        root.addView(statusText, statusParams);

        progressBar = new ProgressBar(this, null, android.R.attr.progressBarStyleHorizontal);
        progressBar.setMax(1000);
        progressBar.setVisibility(View.GONE);
        root.addView(progressBar, new LinearLayout.LayoutParams(
                LinearLayout.LayoutParams.MATCH_PARENT, LinearLayout.LayoutParams.WRAP_CONTENT));

        pickButton = new Button(this);
        pickButton.setText("Choose game folder");
        pickButton.setOnClickListener(v -> launchPicker());
        root.addView(pickButton);

        startButton = new Button(this);
        startButton.setText("Start game");
        startButton.setVisibility(View.GONE);
        startButton.setOnClickListener(v -> startGame());
        root.addView(startButton);

        setContentView(root);
    }

    private void showIdle(String message) {
        busy = false;
        statusText.setText(message);
        progressBar.setVisibility(View.GONE);
        pickButton.setEnabled(true);
        pickButton.setVisibility(View.VISIBLE);
        startButton.setVisibility(hasValidCopy() ? View.VISIBLE : View.GONE);
    }

    private void showBusy(String message) {
        busy = true;
        statusText.setText(message);
        progressBar.setVisibility(View.VISIBLE);
        progressBar.setIndeterminate(true);
        pickButton.setEnabled(false);
        startButton.setVisibility(View.GONE);
    }

    /* ---------- picker ---------- */

    private void launchPicker() {
        if (busy || gameStarted) return;
        pickerLaunched = true;
        Intent intent = new Intent(Intent.ACTION_OPEN_DOCUMENT_TREE);
        intent.addFlags(Intent.FLAG_GRANT_READ_URI_PERMISSION
                | Intent.FLAG_GRANT_PERSISTABLE_URI_PERMISSION);
        startActivityForResult(intent, REQUEST_PICK_FOLDER);
    }

    @Override
    protected void onActivityResult(int requestCode, int resultCode, Intent data) {
        super.onActivityResult(requestCode, resultCode, data);
        if (requestCode != REQUEST_PICK_FOLDER) return;
        pickerLaunched = false;
        if (resultCode != RESULT_OK || data == null || data.getData() == null) {
            showIdle(hasValidCopy()
                    ? "No folder picked. Start the game with the current folder, or choose a different one."
                    : "No folder picked. Choose the folder that contains IGI.exe to continue.");
            return;
        }
        Uri treeUri = data.getData();
        try {
            getContentResolver().takePersistableUriPermission(
                    treeUri, Intent.FLAG_GRANT_READ_URI_PERMISSION);
        } catch (SecurityException e) {
            Log.w(TAG, "game folder: persistable permission refused", e);
        }
        Log.i(TAG, "game folder: folder picked, validating");
        validateAndCopy(treeUri, true);
    }

    /* ---------- validation + copy ---------- */

    private static class Entry {
        String relPath;
        String docId;
        long size; // -1 when the provider does not report it
    }

    private static class Scan {
        List<Entry> files = new ArrayList<>();
        long totalBytes;
        long fingerprint;
    }

    private void validateAndCopy(final Uri treeUri, final boolean fromPicker) {
        showBusy("Checking the picked folder...");
        new Thread(() -> {
            try {
                String rootDocId = resolveGameRoot(treeUri);
                Scan scan = scanTree(treeUri, rootDocId);
                Log.i(TAG, "game folder: validated, " + scan.files.size()
                        + " files, " + scan.totalBytes + " bytes");

                if (hasValidCopy()
                        && String.valueOf(scan.fingerprint).equals(prefs().getString(KEY_FINGERPRINT, null))) {
                    Log.i(TAG, "game folder: unchanged, keeping existing copy");
                    saveConfig(treeUri, scan.fingerprint);
                    runOnUiThread(this::startGame);
                    return;
                }

                copyTree(treeUri, scan);
                String oldUri = prefs().getString(KEY_URI, null);
                saveConfig(treeUri, scan.fingerprint);
                writeMarker(scan);
                if (oldUri != null && !oldUri.equals(treeUri.toString())) {
                    try {
                        getContentResolver().releasePersistableUriPermission(
                                Uri.parse(oldUri), Intent.FLAG_GRANT_READ_URI_PERMISSION);
                    } catch (Exception ignored) {
                    }
                }
                Log.i(TAG, "game folder: copy complete, game data at " + pcDir().getAbsolutePath());
                runOnUiThread(this::startGame);
            } catch (final Exception e) {
                Log.w(TAG, "game folder: " + e.getMessage());
                runOnUiThread(() -> {
                    showIdle(e.getMessage()
                            + "\n\nChoose the folder that contains IGI.exe (or pc/IGI.exe) and try again.");
                    if (!fromPicker) launchPicker();
                });
            }
        }, "game-folder-copy").start();
    }

    /** Returns the document id of the folder that directly contains IGI.exe. */
    private String resolveGameRoot(Uri treeUri) throws Exception {
        String treeDocId = DocumentsContract.getTreeDocumentId(treeUri);
        List<String[]> children = listChildren(treeUri, treeDocId);
        String pcDocId = null;
        for (String[] child : children) {
            if (child[1].equalsIgnoreCase("IGI.exe") && !isDir(child[2])) {
                checkMenusystem(treeUri, children);
                return treeDocId;
            }
            if (child[1].equalsIgnoreCase("pc") && isDir(child[2])) {
                pcDocId = child[0];
            }
        }
        if (pcDocId != null) {
            List<String[]> pcChildren = listChildren(treeUri, pcDocId);
            for (String[] child : pcChildren) {
                if (child[1].equalsIgnoreCase("IGI.exe") && !isDir(child[2])) {
                    checkMenusystem(treeUri, pcChildren);
                    return pcDocId;
                }
            }
        }
        throw new Exception("That folder does not contain IGI.exe, so it is not the game folder.");
    }

    /**
     * The qvm and language files are never part of the APK; they must come
     * from the picked game folder. Native code patches
     * menusystem/mainmenu.qvm + ingamemenu.qvm at start-up and the guest
     * loads language/<lang>/menusystem.res for its menu texts, so a folder
     * without them would only fail later, inside the game.
     */
    private void checkMenusystem(Uri treeUri, List<String[]> siblings) throws Exception {
        boolean menusystemOk = false;
        boolean languageOk = false;
        for (String[] child : siblings) {
            if (!isDir(child[2])) continue;
            if (child[1].equalsIgnoreCase("menusystem")) {
                boolean main = false;
                boolean inGame = false;
                for (String[] menuChild : listChildren(treeUri, child[0])) {
                    if (menuChild[1].equalsIgnoreCase("mainmenu.qvm")) main = true;
                    if (menuChild[1].equalsIgnoreCase("ingamemenu.qvm")) inGame = true;
                }
                if (!main || !inGame) {
                    throw new Exception("The menusystem folder is missing "
                            + (!main ? "mainmenu.qvm" : "ingamemenu.qvm")
                            + ", so this game folder looks incomplete.");
                }
                menusystemOk = true;
            } else if (child[1].equalsIgnoreCase("language")) {
                for (String[] langChild : listChildren(treeUri, child[0])) {
                    if (!isDir(langChild[2])) continue;
                    for (String[] resChild : listChildren(treeUri, langChild[0])) {
                        if (resChild[1].equalsIgnoreCase("menusystem.res")) languageOk = true;
                    }
                }
            }
        }
        if (!menusystemOk) {
            throw new Exception("That folder has IGI.exe but no menusystem folder, "
                    + "so this game folder looks incomplete.");
        }
        if (!languageOk) {
            throw new Exception("That folder has no language/<language>/menusystem.res, "
                    + "so this game folder looks incomplete.");
        }
    }

    private boolean isDir(String mime) {
        return DocumentsContract.Document.MIME_TYPE_DIR.equals(mime);
    }

    /** Each row: {documentId, displayName, mimeType, size, lastModified}. */
    private List<String[]> listChildren(Uri treeUri, String parentDocId) throws Exception {
        Uri childrenUri = DocumentsContract.buildChildDocumentsUriUsingTree(treeUri, parentDocId);
        String[] columns = {
                DocumentsContract.Document.COLUMN_DOCUMENT_ID,
                DocumentsContract.Document.COLUMN_DISPLAY_NAME,
                DocumentsContract.Document.COLUMN_MIME_TYPE,
                DocumentsContract.Document.COLUMN_SIZE,
                DocumentsContract.Document.COLUMN_LAST_MODIFIED,
        };
        List<String[]> rows = new ArrayList<>();
        try (Cursor cursor = getContentResolver().query(childrenUri, columns, null, null, null)) {
            if (cursor == null) throw new Exception("Could not read the picked folder.");
            while (cursor.moveToNext()) {
                String[] row = new String[5];
                for (int i = 0; i < 5; i++) {
                    row[i] = cursor.isNull(i) ? null : cursor.getString(i);
                }
                if (row[0] != null && row[1] != null) rows.add(row);
            }
        }
        return rows;
    }

    private Scan scanTree(Uri treeUri, String rootDocId) throws Exception {
        Scan scan = new Scan();
        long hash = 1125899906842597L;
        Deque<String[]> stack = new ArrayDeque<>();
        stack.push(new String[]{rootDocId, ""});
        while (!stack.isEmpty()) {
            String[] current = stack.pop();
            for (String[] child : listChildren(treeUri, current[0])) {
                String name = child[1];
                if (name.contains("/") || name.contains("\\") || name.equals(".") || name.equals("..")) {
                    continue;
                }
                String rel = current[1].isEmpty() ? name : current[1] + "/" + name;
                if (isDir(child[2])) {
                    stack.push(new String[]{child[0], rel});
                } else {
                    Entry entry = new Entry();
                    // Native code opens IGI.exe by that exact name. Every
                    // other path is copied lower-case: retail installs vary
                    // in case (MenuSystem/MainMenu.qvm, Language/English/...)
                    // while native and guest lookups use one spelling and
                    // Android storage is case-sensitive.
                    entry.relPath = rel.equalsIgnoreCase("IGI.exe")
                            ? "IGI.exe" : rel.toLowerCase(Locale.ROOT);
                    entry.docId = child[0];
                    entry.size = child[3] != null ? parseLong(child[3]) : -1;
                    scan.files.add(entry);
                    if (entry.size > 0) scan.totalBytes += entry.size;
                    hash = hash * 31 + entry.relPath.hashCode();
                    hash = hash * 31 + entry.size;
                    hash = hash * 31 + (child[4] != null ? parseLong(child[4]) : 0);
                }
            }
        }
        if (scan.files.isEmpty()) throw new Exception("That game folder is empty.");
        scan.fingerprint = hash;
        return scan;
    }

    private long parseLong(String value) {
        try {
            return Long.parseLong(value);
        } catch (NumberFormatException e) {
            return 0;
        }
    }

    private void copyTree(Uri treeUri, Scan scan) throws Exception {
        File external = getExternalFilesDir(null);
        if (external == null) throw new Exception("App storage is not available on this device.");
        if (scan.totalBytes > 0 && external.getUsableSpace() < scan.totalBytes) {
            throw new Exception("Not enough free space to copy the game folder ("
                    + (scan.totalBytes / (1024 * 1024)) + " MB needed).");
        }

        File tmp = new File(external, "pc.copying");
        File previous = new File(external, "pc.previous");
        deleteRecursively(tmp);

        Log.i(TAG, "game folder: copy started, " + scan.files.size() + " files");
        long copiedBytes = 0;
        long lastUiUpdate = 0;
        try {
            for (Entry entry : scan.files) {
                File dest = new File(tmp, entry.relPath);
                File parent = dest.getParentFile();
                if (parent != null && !parent.exists() && !parent.mkdirs()) {
                    throw new Exception("Could not create folders in app storage.");
                }
                Uri docUri = DocumentsContract.buildDocumentUriUsingTree(treeUri, entry.docId);
                try (InputStream in = getContentResolver().openInputStream(docUri);
                     OutputStream out = new FileOutputStream(dest)) {
                    if (in == null) throw new Exception("Could not read " + entry.relPath + " from the picked folder.");
                    byte[] buffer = new byte[128 * 1024];
                    int read;
                    while ((read = in.read(buffer)) != -1) {
                        out.write(buffer, 0, read);
                        copiedBytes += read;
                    }
                }
                long now = System.currentTimeMillis();
                if (now - lastUiUpdate > 250) {
                    lastUiUpdate = now;
                    final long done = copiedBytes;
                    runOnUiThread(() -> {
                        if (scan.totalBytes > 0) {
                            progressBar.setIndeterminate(false);
                            progressBar.setProgress((int) (1000 * done / scan.totalBytes));
                            statusText.setText(String.format(Locale.US,
                                    "Copying game folder... %d%%", 100 * done / scan.totalBytes));
                        } else {
                            statusText.setText("Copying game folder... "
                                    + (done / (1024 * 1024)) + " MB");
                        }
                    });
                }
            }
            if (!new File(tmp, "IGI.exe").isFile()) {
                throw new Exception("The copy did not produce IGI.exe; the previous copy was kept.");
            }
        } catch (Exception e) {
            deleteRecursively(tmp);
            throw e;
        }

        // Swap only once the new copy is complete, so a failed copy never
        // destroys a working one.
        runOnUiThread(() -> showBusy("Finishing..."));
        deleteRecursively(previous);
        File pc = pcDir();
        boolean hadPrevious = pc.exists();
        if (hadPrevious && !pc.renameTo(previous)) {
            deleteRecursively(tmp);
            throw new Exception("Could not replace the existing game copy.");
        }
        if (!tmp.renameTo(pc)) {
            if (hadPrevious) previous.renameTo(pc);
            deleteRecursively(tmp);
            throw new Exception("Could not put the copied game folder in place.");
        }
        deleteRecursively(previous);
    }

    private void deleteRecursively(File file) {
        if (file == null || !file.exists()) return;
        File[] children = file.listFiles();
        if (children != null) {
            for (File child : children) deleteRecursively(child);
        }
        file.delete();
    }

    /* ---------- configured state ---------- */

    private SharedPreferences prefs() {
        return getSharedPreferences(PREFS, MODE_PRIVATE);
    }

    private File pcDir() {
        File external = getExternalFilesDir(null);
        return external != null ? new File(external, "pc") : new File("pc");
    }

    private boolean hasValidCopy() {
        if (prefs().getString(KEY_URI, null) == null) return false;
        if (prefs().getInt(KEY_COPY_VERSION, 0) != COPY_VERSION) return false;
        if (!new File(pcDir(), "IGI.exe").isFile()) return false;
        if (!new File(pcDir(), "menusystem/mainmenu.qvm").isFile()) return false;
        if (!new File(pcDir(), "menusystem/ingamemenu.qvm").isFile()) return false;
        if (!hasLanguageCopy()) return false;
        String fingerprint = prefs().getString(KEY_FINGERPRINT, null);
        return fingerprint != null && fingerprint.equals(readMarkerFingerprint());
    }

    private boolean hasLanguageCopy() {
        File[] languages = new File(pcDir(), "language").listFiles();
        if (languages == null) return false;
        for (File language : languages) {
            if (language.isDirectory()
                    && new File(language, "menusystem.res").isFile()) return true;
        }
        return false;
    }

    private String readMarkerFingerprint() {
        File external = getExternalFilesDir(null);
        if (external == null) return null;
        File marker = new File(external, MARKER_NAME);
        try (BufferedReader reader = new BufferedReader(new FileReader(marker))) {
            String line;
            while ((line = reader.readLine()) != null) {
                if (line.startsWith("fingerprint=")) return line.substring("fingerprint=".length()).trim();
            }
        } catch (Exception ignored) {
        }
        return null;
    }

    private void writeMarker(Scan scan) {
        File external = getExternalFilesDir(null);
        if (external == null) return;
        try (FileWriter writer = new FileWriter(new File(external, MARKER_NAME))) {
            writer.write("copy_version=" + COPY_VERSION + "\n");
            writer.write("fingerprint=" + scan.fingerprint + "\n");
            writer.write("files=" + scan.files.size() + "\n");
            writer.write("bytes=" + scan.totalBytes + "\n");
        } catch (Exception e) {
            Log.w(TAG, "game folder: could not write copy marker", e);
        }
    }

    private void saveConfig(Uri treeUri, long fingerprint) {
        prefs().edit()
                .putString(KEY_URI, treeUri.toString())
                .putString(KEY_FINGERPRINT, String.valueOf(fingerprint))
                .putInt(KEY_COPY_VERSION, COPY_VERSION)
                .apply();
    }

    private void startGame() {
        if (gameStarted) return;
        gameStarted = true;
        Log.i(TAG, "game folder: starting game, data at " + pcDir().getAbsolutePath());
        startActivity(new Intent(this, MainActivity.class));
        finish();
    }
}
