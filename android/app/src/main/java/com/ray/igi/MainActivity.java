package com.ray.igi;

import org.libsdl.app.SDLActivity;

/**
 * The game activity. Game data is provided by the user through
 * GameFolderActivity (system folder picker) and lives in the app's
 * external files directory under pc/; nothing is bundled in the APK.
 */
public class MainActivity extends SDLActivity {
    @Override
    protected String[] getLibraries() {
        return new String[] {
            "SDL2",
            "GL",
            "main"
        };
    }
}
