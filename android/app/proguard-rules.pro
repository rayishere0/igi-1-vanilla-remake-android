# SDL and the app are reached from native code through JNI by class and
# method name, so they must keep their names if minification is enabled.
-keep class org.libsdl.app.** { *; }
-keep class com.ray.igi.** { *; }
-keepclasseswithmembernames class * {
    native <methods>;
}
