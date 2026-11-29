//! Builds the vendored NVIDIA PhysX SDK with its own CMake project, compiles the C++
//! bridge, and emits link directives.
//!
//! Environment variables:
//! - `PHYSX5_CONFIG`: `debug`, `checked`, `profile` or `release`. Defaults to `checked`
//!   for Cargo's debug profile and `release` otherwise.
//! - `PHYSX5_PREBUILT_DIR`: use an already built SDK instead of building one. The
//!   directory must contain `include/` (including the generated `PxConfig.h`) and the
//!   static libraries anywhere below it. It must be built from the vendored SDK version
//!   with the same `PHYSX5_CONFIG`.
//! - `PHYSX5_CMAKE_GENERATOR`: override the CMake generator (default: Ninja if found,
//!   except on Windows, where CMake picks Visual Studio).
//! - `CUDAToolkit_ROOT` / `CUDACXX`: locate CUDA for GPU builds.
//! - `CUDAARCHS`: comma-free CMake list of CUDA architectures separated by semicolons.

use std::env;
use std::fs;
use std::path::{Path, PathBuf};
use std::process::Command;
use std::time::SystemTime;

/// Static libraries in link order (dependents before dependencies).
const PHYSX_LIBS: &[&str] = &[
    "PhysXExtensions",
    "PhysXVehicle",
    "PhysXCharacterKinematic",
    "PhysX",
    "PhysXPvdSDK",
    "PhysXCommon",
    "PhysXFoundation",
];

#[derive(Clone, Copy, PartialEq, Eq)]
enum Config {
    Debug,
    Checked,
    Profile,
    Release,
}

impl Config {
    fn from_env() -> Self {
        match env::var("PHYSX5_CONFIG").ok().as_deref() {
            Some("debug") => Self::Debug,
            Some("checked") => Self::Checked,
            Some("profile") => Self::Profile,
            Some("release") => Self::Release,
            Some(other) => {
                panic!("PHYSX5_CONFIG={other:?} is not one of debug, checked, profile, release")
            }
            None if env::var("PROFILE").as_deref() == Ok("debug") => Self::Checked,
            None => Self::Release,
        }
    }

    fn name(self) -> &'static str {
        match self {
            Self::Debug => "debug",
            Self::Checked => "checked",
            Self::Profile => "profile",
            Self::Release => "release",
        }
    }

    /// Preprocessor definitions PhysX uses for this configuration. The bridge must be
    /// compiled with the same ones as the SDK (see source/compiler/cmake/<platform>).
    fn defines(self) -> &'static [(&'static str, &'static str)] {
        match self {
            Self::Debug => &[
                ("_DEBUG", "1"),
                ("PX_DEBUG", "1"),
                ("PX_CHECKED", "1"),
                ("PX_SUPPORT_PVD", "1"),
            ],
            Self::Checked => &[
                ("NDEBUG", "1"),
                ("PX_CHECKED", "1"),
                ("PX_SUPPORT_PVD", "1"),
            ],
            Self::Profile => &[
                ("NDEBUG", "1"),
                ("PX_PROFILE", "1"),
                ("PX_SUPPORT_PVD", "1"),
            ],
            Self::Release => &[("NDEBUG", "1"), ("PX_SUPPORT_PVD", "0")],
        }
    }
}

fn main() {
    let manifest_dir = PathBuf::from(env::var_os("CARGO_MANIFEST_DIR").unwrap());
    let out_dir = PathBuf::from(env::var_os("OUT_DIR").unwrap());
    let vendored = manifest_dir.join("physx");
    let bridge = manifest_dir.join("bridge");

    println!("cargo:rerun-if-changed=build.rs");
    println!("cargo:rerun-if-changed={}", bridge.display());
    println!("cargo:rerun-if-changed={}", vendored.display());
    for var in [
        "DOCS_RS",
        "PHYSX5_CONFIG",
        "PHYSX5_PREBUILT_DIR",
        "PHYSX5_CMAKE_GENERATOR",
        "CUDAToolkit_ROOT",
        "CUDACXX",
        "CUDAARCHS",
        "CC",
        "CXX",
    ] {
        println!("cargo:rerun-if-env-changed={var}");
    }

    // docs.rs has no CMake toolchain; the bindings are pre-generated, so docs build fine.
    if env::var_os("DOCS_RS").is_some() {
        return;
    }

    let target_os = env::var("CARGO_CFG_TARGET_OS").unwrap();
    let target_pointer_width = env::var("CARGO_CFG_TARGET_POINTER_WIDTH").unwrap();
    assert_eq!(
        target_pointer_width, "64",
        "bevy_physx5_sys supports 64-bit targets only"
    );
    let platform = match target_os.as_str() {
        "linux" => "linux",
        "windows" => "windows",
        other => panic!("bevy_physx5_sys does not support target OS {other:?} yet"),
    };

    let config = Config::from_env();
    let gpu_enabled = cfg!(feature = "gpu");
    // The SDK disables its OmniPVD integration in the native release configuration.
    let omni_pvd = cfg!(feature = "omni-pvd") && config != Config::Release;

    let prebuilt = env::var_os("PHYSX5_PREBUILT_DIR");
    let (include_dir, lib_root) = match &prebuilt {
        Some(dir) => {
            let dir = PathBuf::from(dir);
            (dir.join("include"), dir)
        }
        None => {
            let sdk = out_dir.join("physx");
            sync_dir(&vendored, &sdk);
            let lib_root = build_sdk(
                &sdk,
                &bridge,
                &out_dir,
                platform,
                config,
                gpu_enabled,
                omni_pvd,
            );
            (sdk.join("include"), lib_root)
        }
    };
    assert!(
        include_dir.join("PxConfig.h").is_file(),
        "{} has no PxConfig.h; is the SDK configured?",
        include_dir.display()
    );

    let mut libraries = Vec::new();
    collect_files(&lib_root, &mut libraries);
    if prebuilt.is_none() {
        // Source builds put every configuration in its own directory. Visual Studio
        // leaves the other configurations in place after PHYSX5_CONFIG changes.
        libraries
            .retain(|path| path.parent().and_then(Path::file_name) == Some(config.name().as_ref()));
    }
    let gpu_module = gpu_enabled.then(|| {
        let name = if target_os == "windows" {
            "PhysXGpu_64.dll"
        } else {
            "libPhysXGpu_64.so"
        };
        find_library(&libraries, &lib_root, name)
    });
    let omni_pvd_headers = vendored.join("pvdruntime/include");
    compile_bridge(
        &bridge,
        &include_dir,
        config,
        &target_os,
        gpu_module,
        omni_pvd.then_some(omni_pvd_headers.as_path()),
    );
    link_sdk(&libraries, &lib_root, &target_os, omni_pvd);
}

/// Configures and builds the SDK. Returns the directory below which the libraries are.
fn build_sdk(
    sdk: &Path,
    bridge: &Path,
    out_dir: &Path,
    platform: &str,
    config: Config,
    gpu_enabled: bool,
    omni_pvd: bool,
) -> PathBuf {
    let build_dir = out_dir.join("physx-build");
    let lib_dir = out_dir.join("physx-lib");
    fs::create_dir_all(&build_dir).unwrap();
    fs::create_dir_all(&lib_dir).unwrap();

    // On Windows, Ninja only works from a Visual Studio developer shell, so the default
    // (Visual Studio) generator is used unless overridden.
    let generator = env::var("PHYSX5_CMAKE_GENERATOR").ok().or_else(|| {
        if platform == "windows" {
            return None;
        }
        Command::new("ninja")
            .arg("--version")
            .output()
            .ok()
            .filter(|o| o.status.success())
            .map(|_| "Ninja".to_owned())
    });

    let mut configure = Command::new("cmake");
    configure
        .arg("-S")
        .arg(sdk.join("compiler/public"))
        .arg("-B")
        .arg(&build_dir)
        .arg("-Wno-dev")
        .arg(format!("-DTARGET_BUILD_PLATFORM={platform}"))
        .arg("-DPX_OUTPUT_ARCH=x86")
        .arg(format!("-DPHYSX_ROOT_DIR={}", cmake_path(sdk)))
        .arg(format!("-DPX_OUTPUT_LIB_DIR={}", cmake_path(&lib_dir)))
        .arg(format!("-DPX_OUTPUT_BIN_DIR={}", cmake_path(&lib_dir)))
        .arg("-DPX_GENERATE_STATIC_LIBRARIES=ON")
        .arg(if gpu_enabled {
            "-DPX_GENERATE_GPU_PROJECTS=ON"
        } else {
            "-DPX_GENERATE_GPU_PROJECTS=OFF"
        })
        .arg("-DPX_GENERATE_GPU_STATIC_LIBRARIES=OFF")
        .arg("-DPX_BUILDSNIPPETS=OFF")
        .arg(if omni_pvd {
            "-DPX_BUILDPVDRUNTIME=ON"
        } else {
            "-DPX_BUILDPVDRUNTIME=OFF"
        })
        .arg(format!("-DCMAKE_BUILD_TYPE={}", config.name()));
    if gpu_enabled {
        if let Some(root) = env::var_os("CUDAToolkit_ROOT") {
            configure.arg(format!(
                "-DCUDAToolkit_ROOT={}",
                cmake_path(Path::new(&root))
            ));
        }
        let sdk_modules = sdk.join("source/compiler/cmake/modules");
        if let Ok(architectures) = env::var("CUDAARCHS") {
            configure
                .arg(format!("-DCMAKE_CUDA_ARCHITECTURES={architectures}"))
                .arg(format!(
                    "-DPHYSX_CMAKE_MODULES_PATH={};{}",
                    cmake_path(&bridge.join("cmake")),
                    cmake_path(&sdk_modules),
                ));
        } else {
            configure
                .arg("-U")
                .arg("CMAKE_CUDA_ARCHITECTURES")
                .arg(format!(
                    "-DPHYSX_CMAKE_MODULES_PATH={}",
                    cmake_path(&sdk_modules)
                ));
        }
    }
    if platform == "windows" {
        // Match Rust's default dynamic CRT (/MD).
        configure.arg("-DNV_USE_STATIC_WINCRT=OFF");
        // PhysX defaults to /fp:fast on Windows only; precise math makes Windows
        // simulate like Linux, which builds without fast-math.
        configure.arg("-DPX_FLOAT_POINT_PRECISE_MATH=ON");
    }
    if let Some(generator) = &generator {
        configure.arg("-G").arg(generator);
    }
    run(&mut configure, "configure PhysX with CMake");

    let jobs = env::var("NUM_JOBS").unwrap_or_else(|_| "1".to_owned());
    let mut build = Command::new("cmake");
    build
        .arg("--build")
        .arg(&build_dir)
        .arg("--config")
        .arg(config.name())
        .arg("--parallel")
        .arg(jobs);
    run(&mut build, "build PhysX with CMake");

    lib_dir
}

fn compile_bridge(
    bridge: &Path,
    include_dir: &Path,
    config: Config,
    target_os: &str,
    gpu_module: Option<&Path>,
    omni_pvd_headers: Option<&Path>,
) {
    let mut build = cc::Build::new();
    build
        .cpp(true)
        .std("c++17")
        .file(bridge.join("src/bridge.cpp"))
        .file(bridge.join("src/vehicle.cpp"))
        .include(bridge.join("include"))
        .include(include_dir)
        .define("PX_PHYSX_STATIC_LIB", None)
        .warnings(true);
    if let Some(module) = gpu_module {
        let module = format!("\"{}\"", cmake_path(module).replace('"', "\\\""));
        build.define("BPX_GPU_MODULE", module.as_str());
    } else {
        build.define("DISABLE_CUDA_PHYSX", None);
    }
    for (name, value) in config.defines() {
        build.define(name, Some(*value));
    }
    if let Some(headers) = omni_pvd_headers {
        build.include(headers).define("PX_SUPPORT_OMNI_PVD", "1");
    } else {
        build.define("PX_SUPPORT_OMNI_PVD", "0");
    }
    if target_os == "windows" {
        build.define("WIN32", None).define("WIN64", None);
    } else {
        build
            .flag("-fno-exceptions")
            .flag("-fno-rtti")
            .flag_if_supported("-Wextra");
    }
    build.compile("bpx_bridge");
}

fn link_sdk(libraries: &[PathBuf], lib_root: &Path, target_os: &str, omni_pvd: bool) {
    let (prefix, suffix) = if target_os == "windows" {
        ("", "_static_64.lib")
    } else {
        ("lib", "_static_64.a")
    };

    for lib in PHYSX_LIBS
        .iter()
        .copied()
        .chain(omni_pvd.then_some("PVDRuntime"))
    {
        let file_name = format!("{prefix}{lib}{suffix}");
        let path = find_library(libraries, lib_root, &file_name);
        println!(
            "cargo:rustc-link-search=native={}",
            path.parent().unwrap().display()
        );
        println!("cargo:rustc-link-lib=static={lib}_static_64");
    }
    if omni_pvd && target_os == "windows" {
        println!("cargo:rustc-link-lib=dylib=ws2_32");
    }
}

fn find_library<'a>(libraries: &'a [PathBuf], lib_root: &Path, name: &str) -> &'a Path {
    libraries
        .iter()
        .find(|path| path.file_name().is_some_and(|file| file == name))
        .unwrap_or_else(|| panic!("{name} not found below {}", lib_root.display()))
}

/// Copies `src` into `dst`, skipping files whose size and modification time are
/// unchanged, so CMake's incremental build keeps working across Cargo rebuilds.
fn sync_dir(src: &Path, dst: &Path) {
    fs::create_dir_all(dst).unwrap();
    for entry in fs::read_dir(src).unwrap() {
        let entry = entry.unwrap();
        let from = entry.path();
        let to = dst.join(entry.file_name());
        if entry.file_type().unwrap().is_dir() {
            sync_dir(&from, &to);
        } else if !same_file_state(&from, &to) {
            fs::copy(&from, &to).unwrap();
            let modified = fs::metadata(&from).and_then(|m| m.modified()).unwrap();
            fs::File::options()
                .write(true)
                .open(&to)
                .and_then(|f| f.set_modified(modified))
                .unwrap();
        }
    }
}

fn same_file_state(a: &Path, b: &Path) -> bool {
    fn state(p: &Path) -> Option<(u64, SystemTime)> {
        let m = fs::metadata(p).ok()?;
        Some((m.len(), m.modified().ok()?))
    }
    matches!((state(a), state(b)), (Some(x), Some(y)) if x == y)
}

fn collect_files(dir: &Path, out: &mut Vec<PathBuf>) {
    let Ok(entries) = fs::read_dir(dir) else {
        return;
    };
    for entry in entries.flatten() {
        let path = entry.path();
        if path.is_dir() {
            collect_files(&path, out);
        } else {
            out.push(path);
        }
    }
}

fn cmake_path(p: &Path) -> String {
    p.display().to_string().replace('\\', "/")
}

fn run(cmd: &mut Command, what: &str) {
    let status = cmd.status().unwrap_or_else(|e| {
        panic!("failed to {what}: could not run {cmd:?}: {e}. Is CMake installed?")
    });
    assert!(
        status.success(),
        "failed to {what}: {cmd:?} exited with {status}"
    );
}
