use std::{env, fs};

// Gate the primitive-sequence layout on the ROS distro, like other distro
// differences in rclrs (starting with Lyrical, primitive sequences carry extra
// ABI flags; see `Sequence`/`BufferFlags`).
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
    println!("cargo:rustc-check-cfg=cfg(rosidl_buffer_abi)");
    println!("cargo:rerun-if-env-changed=AMENT_PREFIX_PATH");
    println!("cargo:rerun-if-changed=build.rs");
    let buffers = env::var_os("CARGO_FEATURE_ROSIDL_BUFFER").is_some();
    if env::var_os("CARGO_FEATURE_USE_ROS_SHIM").is_some() {
        if buffers {
            println!("cargo:rustc-cfg=rosidl_buffer_abi");
        }
        return;
    }
    let prefixes = env::var_os("AMENT_PREFIX_PATH")
        .expect("AMENT_PREFIX_PATH is not set; source the ROS installation first");
    let prefixes: Vec<_> = env::split_paths(&prefixes).collect();
    let header = prefixes
        .iter()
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
    let buffer_abi = fs::read_to_string(&header)
        .unwrap()
        .contains("is_rosidl_buffer");
    if buffer_abi {
        println!("cargo:rustc-cfg=rosidl_buffer_abi");
    }
    assert!(
        !buffers || buffer_abi,
        "rosidl-buffer requires buffer-enabled rosidl_runtime_c headers"
    );
    for prefix in prefixes {
        println!(
            "cargo:rustc-link-search=native={}",
            prefix.join("lib").display()
        );
    }
}
