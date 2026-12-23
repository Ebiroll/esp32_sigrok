#!/bin/sh
# Start the DSRemote fork with the locally unpacked
# libsigrokdecode. Override DSREMOTE / SIGROK_ROOT if yours live elsewhere.
DSREMOTE=${DSREMOTE:-$HOME/play/DSRemote}
SIGROK_ROOT=${SIGROK_ROOT:-$HOME/.local/sigrok/root/usr}
LIBDIR=$SIGROK_ROOT/lib/x86_64-linux-gnu
if [ ! -x "$DSREMOTE/dsremote" ]; then
    echo "building DSRemote in $DSREMOTE" >&2
    ( cd "$DSREMOTE" && PKG_CONFIG_PATH=$LIBDIR/pkgconfig qmake6 && make -j"$(nproc)" ) || exit 1
fi
export LD_LIBRARY_PATH=$LIBDIR${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}
export SIGROKDECODE_DIR=$SIGROK_ROOT/share/libsigrokdecode/decoders
exec "$DSREMOTE/dsremote" "$@"
