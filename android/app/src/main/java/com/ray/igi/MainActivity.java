package com.ray.igi;

import android.os.Bundle;
import java.io.File;
import java.io.FileOutputStream;
import java.io.InputStream;
import java.io.OutputStream;
import org.libsdl.app.SDLActivity;

public class MainActivity extends SDLActivity {
    @Override
    protected void onCreate(Bundle savedInstanceState) {
        copyAssetsIfNeeded();
        super.onCreate(savedInstanceState);
    }

    private void copyAssetsIfNeeded() {
        try {
            File destDir = getExternalFilesDir(null);
            if (destDir == null) return;
            copyAssetFolder("pc", new File(destDir, "pc"));
        } catch (Exception e) {
            e.printStackTrace();
        }
    }

    private void copyAssetFolder(String srcFolder, File destDir) {
        try {
            try (InputStream in = getAssets().open(srcFolder)) {
                copyInputStreamToFile(in, destDir);
                return;
            } catch (Exception isNotFile) {
                // Directory
            }

            String[] files = getAssets().list(srcFolder);
            if (files != null && files.length > 0) {
                if (!destDir.exists()) destDir.mkdirs();
                for (String file : files) {
                    String childSrc = srcFolder.isEmpty() ? file : srcFolder + "/" + file;
                    File childDest = new File(destDir, file);
                    copyAssetFolder(childSrc, childDest);
                }
            }
        } catch (Exception e) {
            e.printStackTrace();
        }
    }

    private void copyInputStreamToFile(InputStream in, File destFile) {
        if (destFile.exists() && destFile.length() > 0) return;
        if (destFile.getParentFile() != null && !destFile.getParentFile().exists()) {
            destFile.getParentFile().mkdirs();
        }
        try (OutputStream out = new FileOutputStream(destFile)) {
            byte[] buffer = new byte[16384];
            int read;
            while ((read = in.read(buffer)) != -1) {
                out.write(buffer, 0, read);
            }
        } catch (Exception e) {
            e.printStackTrace();
        }
    }

    @Override
    protected String[] getLibraries() {
        return new String[] {
            "SDL2",
            "GL",
            "main"
        };
    }
}
