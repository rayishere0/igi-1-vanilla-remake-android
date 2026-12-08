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
            String[] files = getAssets().list(srcFolder);
            if (files == null || files.length == 0) {
                copyAssetFile(srcFolder, destDir);
            } else {
                if (!destDir.exists()) destDir.mkdirs();
                for (String file : files) {
                    copyAssetFolder(srcFolder + "/" + file, new File(destDir, file));
                }
            }
        } catch (Exception e) {
            e.printStackTrace();
        }
    }

    private void copyAssetFile(String srcPath, File destFile) {
        if (destFile.exists() && destFile.length() > 0) return;
        try (InputStream in = getAssets().open(srcPath);
             OutputStream out = new FileOutputStream(destFile)) {
            byte[] buffer = new byte[8192];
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
