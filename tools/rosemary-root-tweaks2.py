#!/usr/bin/env python3
"""Wallpaper, widgets and stock apps on the rosemary root, after tools/sweet-root-tweaks.py.

  sudo rosemary-root-tweaks2.py MOUNTED_ROOT

All four fixes come from joranv1/ios-sailfish and Wojtacho/ios-unsweet, which
hit this same set of symptoms (PosterBoard crashing in
_stateLock_setupSwitcherConfigurationForFirstTime -- "no wallpaper provider",
widgets white, the widget screen black):

  feature flag    ExtensionKit enforce_xpc_cache_code_signing off. Extension
                  point definitions (System/Library/xpc/extensions.plist) are
                  checked through a detached .sig that needs the trust caches
                  this kernel does not have; with the check on, installd
                  rejects every app extension -- wallpapers and widgets among
                  them, which is why there is no wallpaper provider.
  migration       DataMigration runs once on the first boot (the
                  /private/var/datamigrator/migrate sentinel): it registers the
                  app extensions. sweet-root-tweaks.py skips it through
                  LastSystemVersion, which left LaunchServices with 1 of 524
                  extensions on sailfish; that is undone here.
  fairplayd       out of the launchd cache: no FairPlay kext, so it exits at
                  launch and launchd relaunches it forever, and locationd (and
                  with it the CoreLocation migrator) blocks on a MIG request
                  that never gets a reply -- the first boot of migration hung
                  for an hour+ until the job was removed.
  stock apps      the apps still in /private/var/staged_system_apps move into
                  /Applications with their widget and poster extensions; iOS
                  would install them on the first boot, which fails on code
                  signing here.
  wallpapers      the stock wallpapers' HEIC layers get PNG twins and each
                  main.caml points at them: there is no hardware HEVC decoder,
                  so an HEIC layer decodes to nothing and the wallpaper is
                  black. Needs heif-convert (Ubuntu: libheif-examples, and
                  libheif-plugin-libde265 to decode HEVC). The HEIC files stay.

The device tree's gamut is the other half (sRGB, not P3) and lives in
tools/mkadt_rosemary.py -- rebuild the ADT for that, not this script.
"""
import glob, os, plistlib, shutil, subprocess, sys

MOBILE = 501
KEEP_FREE = 2 << 30          # PNG wallpapers never take the volume under 2 GiB free


def load(path):
    with open(path, 'rb') as f:
        return plistlib.load(f)


def no_fairplayd(root):
    path = os.path.join(root, 'System/Library/xpc/launchd.plist')
    st = os.stat(path)
    plist = load(path)
    gone = [k for k in plist['LaunchDaemons'] if k.endswith('/com.apple.fairplayd.H2.plist')]
    for k in gone:
        del plist['LaunchDaemons'][k]
    with open(path, 'wb') as f:
        plistlib.dump(plist, f, fmt=plistlib.FMT_BINARY)
    os.chown(path, st.st_uid, st.st_gid)
    os.chmod(path, st.st_mode & 0o7777)
    print('launchd.plist: fairplayd.H2 removed' if gone else 'launchd.plist: no fairplayd.H2 job')


def feature_flag(root):
    d = os.path.join(root, 'private/var/preferences/FeatureFlags/Domain')
    os.makedirs(d, exist_ok=True)
    path = os.path.join(d, 'ExtensionKit.plist')
    with open(path, 'wb') as f:
        plistlib.dump({'enforce_xpc_cache_code_signing': {'Enabled': False}}, f, fmt=plistlib.FMT_XML)
    os.chown(path, 0, 0)
    os.chmod(path, 0o644)
    print('feature flag ExtensionKit/enforce_xpc_cache_code_signing off')


def migration(root):
    path = os.path.join(root, 'private/var/mobile/Library/Preferences/com.apple.migration.plist')
    if os.path.exists(path):
        with open(path, 'rb') as f:
            data = plistlib.load(f)
        st = os.stat(path)
        for k in ('LastSystemVersion', 'DMUserDataDisposition'):
            data.pop(k, None)
        if data:
            with open(path, 'wb') as f:
                plistlib.dump(data, f, fmt=plistlib.FMT_BINARY)
            os.chown(path, st.st_uid, st.st_gid)
        else:
            os.remove(path)
        print('migration: LastSystemVersion removed')
    else:
        print('migration: no com.apple.migration.plist')
    sentinel = os.path.join(root, 'private/var/datamigrator/migrate')
    os.makedirs(os.path.dirname(sentinel), exist_ok=True)
    open(sentinel, 'a').close()
    os.chown(sentinel, MOBILE, MOBILE)
    print('migration: runs once on the first boot (datamigrator/migrate)')


def stock_apps(root):
    staged = os.path.join(root, 'private/var/staged_system_apps')
    if not os.path.isdir(staged):
        print('stock apps: no private/var/staged_system_apps (already installed?)')
        return
    moved, removed = [], []
    for app in sorted(glob.glob(os.path.join(staged, '*.app'))):
        name = os.path.basename(app)
        dst = os.path.join(root, 'Applications', name)
        if os.path.exists(dst):
            print('kept existing', os.path.relpath(dst, root))
            continue
        try:
            os.rename(app, dst)                # same volume: owners and modes stay
            moved.append(name)
        except OSError as e:
            removed.append(f'{name} ({e})')
    print(f'stock apps: {len(moved)} into /Applications: {" ".join(moved)}')
    if removed:
        print(f'stock apps: {len(removed)} not moved: {" ".join(removed)}')


def wallpapers(root):
    base = os.path.join(root, 'Library/Wallpaper/Collections')
    if not os.path.isdir(base):
        print('no', os.path.relpath(base, root))
        return
    if shutil.which('heif-convert') is None:
        sys.exit('wallpapers: heif-convert not found (Ubuntu: sudo apt install libheif-examples libheif-plugin-libde265)')
    converted = 0
    failed = []
    low = False
    free0 = shutil.disk_usage(root).free
    for dirpath, _, files in list(os.walk(base)):
        for name in files:
            if not name.lower().endswith('.heic'):
                continue
            heic = os.path.join(dirpath, name)
            png = os.path.splitext(heic)[0] + '.png'
            if not os.path.exists(png) and shutil.disk_usage(root).free < KEEP_FREE:
                if not low:
                    print(f'wallpapers: stopped converting, under {KEEP_FREE >> 30} GiB free')
                low = True
                continue
            if not os.path.exists(png):
                r = subprocess.run(['heif-convert', heic, png], stdout=subprocess.PIPE,
                                   stderr=subprocess.STDOUT, text=True)
                if r.returncode != 0 or not os.path.exists(png):
                    failed.append(os.path.relpath(heic, root))
                    print('heif-convert failed:', os.path.relpath(heic, root), r.stdout.strip()[-300:])
                    continue
                st = os.stat(heic)
                os.chown(png, st.st_uid, st.st_gid)
                os.chmod(png, st.st_mode & 0o7777)
            converted += 1
    edited = 0
    for dirpath, _, files in os.walk(base):
        if 'main.caml' not in files:
            continue
        caml = os.path.join(dirpath, 'main.caml')
        with open(caml, 'rb') as f:
            text = f.read()
        if b'.HEIC"' not in text and b'.heic"' not in text:
            continue
        new = text
        assets = os.path.join(dirpath, 'assets')
        for name in (os.listdir(assets) if os.path.isdir(assets) else []):
            stem, ext = os.path.splitext(name)
            if ext.lower() == '.heic' and os.path.exists(os.path.join(assets, stem + '.png')):
                new = new.replace(name.encode() + b'"', stem.encode() + b'.png"')
        if new == text:
            continue
        with open(caml, 'wb') as f:
            f.write(new)
        edited += 1
    free1 = shutil.disk_usage(root).free
    print(f'wallpapers: {converted} HEIC layers as PNG, {len(failed)} failed, {edited} main.caml edited, '
          f'{(free0 - free1) >> 20} MiB used, {free1 >> 20} MiB free')
    if failed and converted == 0:
        sys.exit('wallpapers: no HEIC layer could be converted (is the libde265 plugin installed?)')


def main():
    if len(sys.argv) != 2 or not os.path.isdir(os.path.join(sys.argv[1], 'System/Library/xpc')):
        sys.exit(__doc__)
    root = sys.argv[1]
    no_fairplayd(root)
    feature_flag(root)
    migration(root)
    stock_apps(root)
    wallpapers(root)


if __name__ == '__main__':
    main()