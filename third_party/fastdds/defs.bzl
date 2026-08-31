"""Generate Fast DDS C++ types from IDL installed by a ROS 2 workspace."""

load("@rules_cc//cc:defs.bzl", "cc_library")


def _bool_flag_impl(ctx):
    return []


bool_flag = rule(
    implementation = _bool_flag_impl,
    build_setting = config.bool(flag = True),
)


def _fastdds_idl_impl(ctx):
    out = ctx.actions.declare_directory(ctx.label.name)
    shell_env = ctx.configuration.default_shell_env
    workspace = shell_env.get("ROS2_INTERFACES_DIR")
    generator = shell_env.get("FASTDDSGEN_BIN", "")
    if not workspace:
        fail("ROS2_INTERFACES_DIR must point to the ROS 2 workspace root")

    source = "%s/install/%s/share/%s/%s/%s.idl" % (
        workspace,
        ctx.attr.package_name,
        ctx.attr.package_name,
        ctx.attr.subfolder,
        ctx.attr.message_name,
    )
    command = """
set -euo pipefail
source="{source}"
out="{out}"
fastddsgen_bin="{generator}"

if [ ! -f "$source" ]; then
  echo "Missing generated ROS 2 IDL: $source" >&2
  echo "Build the selected ROS 2 interface package with colcon first." >&2
  exit 1
fi
if [ -z "$fastddsgen_bin" ] && [ -x /usr/bin/fastddsgen ]; then
  fastddsgen_bin=/usr/bin/fastddsgen
fi
if [ -z "$fastddsgen_bin" ]; then
  fastddsgen_bin=$(command -v fastddsgen || true)
fi
if [ -z "$fastddsgen_bin" ]; then
  echo "fastddsgen was not found" >&2
  exit 1
fi

tmp=$(mktemp -d)
trap "rm -rf $tmp" EXIT
"$fastddsgen_bin" -replace -typeros2 -d "$tmp" "$source"
mkdir -p "$out"
find "$tmp" -type f | while read -r file; do
  case "$file" in
    *.h|*.hpp|*.cxx|*.cpp) cp "$file" "$out/" ;;
  esac
done
""".format(
        source = source,
        out = out.path,
        generator = generator,
    )
    ctx.actions.run_shell(
        outputs = [out],
        command = command,
        mnemonic = "FastDDSGen",
        use_default_shell_env = True,
        execution_requirements = {"local": "1"},
    )
    return [DefaultInfo(files = depset([out]))]


_fastdds_idl_gen = rule(
    implementation = _fastdds_idl_impl,
    attrs = {
        "package_name": attr.string(mandatory = True),
        "message_name": attr.string(mandatory = True),
        "subfolder": attr.string(default = "msg"),
    },
)


def fastdds_idl_library(name, package_name, message_name, subfolder = "msg", **kwargs):
    """Generate Fast DDS message, getter/setter, and PubSub C++ code from installed ROS 2 IDL."""
    generated = name + "_generated"
    _fastdds_idl_gen(
        name = generated,
        package_name = package_name,
        message_name = message_name,
        subfolder = subfolder,
    )
    cc_library(
        name = name,
        srcs = [":" + generated],
        hdrs = [":" + generated],
        includes = [generated],
        deps = ["@fastdds_system//:fastdds"],
        features = ["-layering_check", "-parse_headers"],
        **kwargs
    )
