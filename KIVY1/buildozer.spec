[app]

# (str) Title of your application
title = Doobe Jog

# (str) Package name — APK 파일명에 사용됨
package.name = doobe_jog

# (str) Package domain (needed for android/ios packaging)
package.domain = doobe.bingsu

# (str) Source code where the main.py live
source.dir = .

# (list) Source files to include (let empty to include all the files)
source.include_exts = py,png,jpg,kv,atlas,ttf,json

# (list) List of inclusions using pattern matching
#source.include_patterns = assets/*,images/*.png

# (list) Source files to exclude (let empty to not exclude anything)
source.exclude_exts = spec

# (list) List of directory to exclude (let empty to not exclude anything)
source.exclude_dirs = tests, bin, .buildozer, __pycache__

# (list) List of exclusions using pattern matching
# Do not prefix with './'
source.exclude_patterns = README.md, license

# (str) Application versioning (method 1)
version = 0.1.0

# (str) Application icon — 골룸 placeholder. 사용자가 진짜 골룸 이미지로 교체 가능
# (PNG, 권장 512x512). source.dir 기준 상대 경로.
icon.filename = %(source.dir)s/icon.png

# (str) Presplash (앱 시작 화면) — 아이콘과 동일 사용
presplash.filename = %(source.dir)s/icon.png

# (list) Application requirements
# python-for-android 가 Android 용 SSL 인증서 / openssl 빌드 포함.
# requests 는 urllib 보다 SSL 처리가 안정적이며 Android 빌드 케이스 많음.
# certifi 는 SSL CA 번들 제공.
requirements = python3, kivy, openssl, certifi, requests, urllib3, charset-normalizer, idna

# (str) Supported orientation (one of landscape, sensorLandscape, portrait or all)
orientation = portrait

# (bool) Indicate if the application should be fullscreen or not
fullscreen = 0

# (list) Permissions
android.permissions = android.permission.INTERNET, android.permission.ACCESS_NETWORK_STATE, android.permission.ACCESS_WIFI_STATE

# (bool) HTTPS 인증서 검증 강화 — Network Security Config 사용
# (str) Application name
android.allow_cleartext_traffic = True

# (int) Target Android API, should be as high as possible.
android.api = 33

# (int) Minimum API your APK / AAB will support.
android.minapi = 21

# (str) Android NDK version to use
#android.ndk = 25b

# (bool) Use --private data storage (True) or --dir public storage (False)
#android.private_storage = True

# (str) Android logcat filters to use
#android.logcat_filters = *:S python:D

# (bool) Copy library instead of making a libpymodules.so
#android.copy_libs = 1

# (str) The Android arch to build for, choices: armeabi-v7a, arm64-v8a, x86, x86_64
android.archs = arm64-v8a, armeabi-v7a

# (bool) enables Android auto backup feature (Android API >=23)
android.allow_backup = True


[buildozer]

# (int) Log level (0 = error only, 1 = info, 2 = debug (with command output))
log_level = 2

# (int) Display warning if buildozer is run as root (0 = False, 1 = True)
warn_on_root = 1
