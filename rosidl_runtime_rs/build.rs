cfg_if::cfg_if! {
    if #[cfg(not(feature="use_ros_shim"))] {
        use std::env;

        const AMENT_PREFIX_PATH: &str = "AMENT_PREFIX_PATH";

        fn get_env_var_or_abort(env_var: &'static str) -> String {
            if let Ok(value) = env::var(env_var) {
                value
            } else {
                panic!(
                    "{} environment variable not set - please source ROS 2 installation first.",
                    env_var
                );
            }
        }

        /// Compiles the probe that reports the layout of the installed C
        /// sequence structs, so that the tests can check `Sequence<T>` against
        /// this ROS installation instead of against a Rust recreation of those
        /// structs.
        #[cfg(feature = "abi_check")]
        fn compile_sequence_abi_probe(ament_prefix_path_list: &str) {
            let mut probe = cc::Build::new();
            for ament_prefix_path in env::split_paths(ament_prefix_path_list) {
                // Iron and later nest the headers of a package one level
                // deeper, so offer both conventions and let the compiler pick.
                let include_path = ament_prefix_path.join("include");
                probe.include(include_path.join("rosidl_runtime_c"));
                probe.include(include_path.join("builtin_interfaces"));
                probe.include(include_path);
            }
            probe
                .file("src/sequence_abi.c")
                .compile("rosidl_rs_sequence_abi");

            println!("cargo:rustc-cfg=has_c_abi_probe");
        }
    }
}

// The documentation shim selects its sequence ABI from the ROS distro;
// native builds inspect the installed headers.
const ROS_DISTRO: &str = "ROS_DISTRO";
const KNOWN_DISTROS: &[&str] = &["humble", "jazzy", "kilted", "lyrical", "rolling"];

fn get_ros_distro() -> String {
    std::env::var(ROS_DISTRO)
        .or_else(|_| {
            if std::env::var("CARGO_FEATURE_USE_ROS_SHIM").is_ok() {
                rustflags::from_env()
                    .find_map(|f| match f {
                        rustflags::Flag::Cfg { name, value } if name.as_str() == "ros_distro" => {
                            value
                        }
                        _ => None,
                    })
                    .ok_or_else(|| "Missing --cfg ros_distro in RUSTFLAGS".to_string())
            } else {
                Err(format!("Set {ROS_DISTRO} or use ROS shim"))
            }
        })
        .expect("Failed to determine ROS distro")
}

fn main() {
    println!(
        "cargo:rustc-check-cfg=cfg(ros_distro, values(\"{}\"))",
        KNOWN_DISTROS.join("\", \"")
    );
    let ros_distro = get_ros_distro();
    println!("cargo:rustc-cfg=ros_distro=\"{ros_distro}\"");
    println!("cargo:rustc-check-cfg=cfg(rosidl_buffer_abi)");
    // Set when the `rosidl-buffer` feature is on and the sequence ABI has buffers.
    // The feature is ignored on older ABIs, so it stays additive.
    println!("cargo:rustc-check-cfg=cfg(rosidl_buffer_bridge)");
    println!("cargo:rerun-if-env-changed=AMENT_PREFIX_PATH");
    #[cfg(feature = "use_ros_shim")]
    let buffer_abi = !matches!(ros_distro.as_str(), "humble" | "jazzy" | "kilted");
    println!("cargo:rerun-if-env-changed={ROS_DISTRO}");
    println!("cargo:rustc-check-cfg=cfg(has_c_abi_probe)");

    #[cfg(not(feature = "use_ros_shim"))]
    let buffer_abi;
    #[cfg(not(feature = "use_ros_shim"))]
    {
        let ament_prefix_path_list = get_env_var_or_abort(AMENT_PREFIX_PATH);
        let header = env::split_paths(&ament_prefix_path_list)
            .flat_map(|prefix| {
                ["include/rosidl_runtime_c", "include"].map(|include| {
                    prefix
                        .join(include)
                        .join("rosidl_runtime_c/primitives_sequence.h")
                })
            })
            .find(|path| path.is_file())
            .expect("rosidl_runtime_c headers are missing");
        println!("cargo:rerun-if-changed={}", header.display());
        buffer_abi = std::fs::read_to_string(&header)
            .unwrap()
            .contains("is_rosidl_buffer");

        for ament_prefix_path in env::split_paths(&ament_prefix_path_list) {
            let library_path = ament_prefix_path.join("lib");
            println!("cargo:rustc-link-search=native={}", library_path.display());
        }

        #[cfg(feature = "abi_check")]
        compile_sequence_abi_probe(&ament_prefix_path_list);

        #[cfg(feature = "rosidl-buffer")]
        if buffer_abi {
            build_buffer_bridge(&ament_prefix_path_list);
        }
    }
    if buffer_abi {
        println!("cargo:rustc-cfg=rosidl_buffer_abi");
    }
    #[cfg(feature = "rosidl-buffer")]
    if buffer_abi {
        println!("cargo:rustc-cfg=rosidl_buffer_bridge");
    } else {
        println!(
            "cargo:warning=the rosidl-buffer feature is ignored: ROS 2 {ros_distro} has no buffer support"
        );
    }

    // Invalidate the built crate whenever this script changes
    println!("cargo:rerun-if-changed=build.rs");
}

#[cfg(all(feature = "rosidl-buffer", not(feature = "use_ros_shim")))]
fn build_buffer_bridge(ament_prefix_path: &str) {
    let prefixes: Vec<_> = std::env::split_paths(ament_prefix_path).collect();
    let include_directory = |package: &str, header: &str| {
        prefixes
            .iter()
            .flat_map(|prefix| [prefix.join("include").join(package), prefix.join("include")])
            .find(|directory| directory.join(package).join(header).is_file())
            .unwrap_or_else(|| panic!("{package} headers are missing from AMENT_PREFIX_PATH"))
    };
    let buffer_include = include_directory("rosidl_buffer", "buffer.hpp");
    cxx_build::CFG.exported_header_dirs.push(&buffer_include);
    cxx_build::bridge("src/native.rs")
        .file("src/buffer_bridge.cpp")
        .include(&buffer_include)
        .include(include_directory("rcutils", "logging_macros.h"))
        .std("c++20")
        .compile("rosidl_runtime_rs_buffer_bridge");

    for library in ["rosidl_buffer", "rosidl_runtime_c", "rcutils"] {
        let library_path = prefixes
            .iter()
            .map(|prefix| prefix.join("lib"))
            .find(|directory| {
                [
                    format!("lib{library}.so"),
                    format!("lib{library}.dylib"),
                    format!("{library}.lib"),
                ]
                .iter()
                .any(|name| directory.join(name).is_file())
            })
            .unwrap_or_else(|| panic!("{library} is missing from AMENT_PREFIX_PATH"));
        println!("cargo:rustc-link-search=native={}", library_path.display());
        println!("cargo:rustc-link-lib={library}");
    }
    println!("cargo:rerun-if-changed={}", buffer_include.display());
    for file in [
        "src/native.rs",
        "src/buffer_bridge.cpp",
        "src/buffer_bridge.hpp",
    ] {
        println!("cargo:rerun-if-changed={file}");
    }
}
