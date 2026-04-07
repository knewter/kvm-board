use std::collections::HashMap;
use std::path::{Path, PathBuf};
use std::process::Stdio;
use std::time::Duration;

use tokio::io::{AsyncBufReadExt, AsyncReadExt, AsyncWriteExt, BufReader};
use tokio::net::UnixStream;
use tokio::process::{Child, Command};

use crate::config::DeviceConfig;

/// A running QEMU instance with its chardev sockets.
pub struct QemuInstance {
    pub refdes: String,
    pub name: String,
    pub child: Child,
    pub gdb_port: u16,
    pub qmp_socket_path: PathBuf,
    pub chardev_socket_paths: HashMap<String, PathBuf>,
}

/// Spawns a QEMU process with chardev Unix sockets, QMP control, and GDB stub.
///
/// The instance starts paused (`-S`); call `gdb_continue` to release it.
pub async fn spawn(
    device: &DeviceConfig,
    socket_dir: &Path,
) -> Result<QemuInstance, Box<dyn std::error::Error>> {
    let qmp_socket_path = socket_dir.join(format!("{}-qmp.sock", device.refdes));

    // Build chardev socket paths
    let mut chardev_socket_paths: HashMap<String, PathBuf> = HashMap::new();
    for (label, chardev_id) in &device.chardevs {
        let path = socket_dir.join(format!("{}-{}.sock", device.refdes, chardev_id));
        chardev_socket_paths.insert(label.clone(), path);
    }

    // Clean up stale socket files
    let _ = std::fs::remove_file(&qmp_socket_path);
    for path in chardev_socket_paths.values() {
        let _ = std::fs::remove_file(path);
    }

    // Build QEMU command arguments
    let mut args: Vec<String> = Vec::new();

    args.push("-M".into());
    args.push(device.machine.clone());
    args.push("-nographic".into());
    args.push("-S".into());

    // Firmware: empty → no firmware (bare machine), .iso → -cdrom, else → -kernel
    let firmware_str = device.firmware.to_string_lossy().to_string();
    if firmware_str.is_empty() {
        // No firmware — boot to machine default (e.g. OpenSBI for riscv64 virt)
    } else if firmware_str.ends_with(".iso") {
        args.push("-cdrom".into());
        args.push(firmware_str.clone());
        args.push("-m".into());
        args.push("512M".into());
    } else {
        args.push("-kernel".into());
        args.push(firmware_str.clone());
    }

    // GDB stub
    args.push("-gdb".into());
    args.push(format!("tcp::{}", device.gdb_port));

    // QMP control socket
    args.push("-chardev".into());
    args.push(format!(
        "socket,id=qmp,path={},server=on,wait=off",
        qmp_socket_path.display()
    ));
    args.push("-mon".into());
    args.push("chardev=qmp,mode=control".into());

    // Extra QMP sockets (e.g. for kvm-bridge HID injection, ATX control)
    for (i, name) in device.extra_qmp.iter().enumerate() {
        let extra_path = socket_dir.join(format!("{}-{}.sock", device.refdes, name));
        let _ = std::fs::remove_file(&extra_path);
        let id = format!("qmp{}", i + 1);
        args.push("-chardev".into());
        args.push(format!(
            "socket,id={},path={},server=on,wait=off",
            id,
            extra_path.display()
        ));
        args.push("-mon".into());
        args.push(format!("chardev={},mode=control", id));
    }

    // Chardev serial sockets
    for (_label, chardev_id) in &device.chardevs {
        let sock_path = socket_dir.join(format!("{}-{}.sock", device.refdes, chardev_id));
        args.push("-chardev".into());
        args.push(format!(
            "socket,id={},path={},server=on,wait=off",
            chardev_id,
            sock_path.display()
        ));
        args.push("-serial".into());
        args.push(format!("chardev:{}", chardev_id));
    }

    let child = Command::new(&device.qemu_bin)
        .args(&args)
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .map_err(|e| {
            format!(
                "Failed to spawn {} for {}: {} (is {} installed?)",
                device.qemu_bin, device.refdes, e, device.qemu_bin
            )
        })?;

    let pid = child.id().unwrap_or(0);
    tracing::info!(
        refdes = %device.refdes,
        bin = %device.qemu_bin,
        machine = %device.machine,
        gdb_port = device.gdb_port,
        pid = pid,
        "Spawned QEMU instance"
    );

    Ok(QemuInstance {
        refdes: device.refdes.clone(),
        name: device.name.clone(),
        child,
        gdb_port: device.gdb_port,
        qmp_socket_path,
        chardev_socket_paths,
    })
}

/// Sends a GDB RSP continue command to release a paused QEMU instance.
pub async fn gdb_continue(port: u16) -> Result<(), Box<dyn std::error::Error>> {
    let mut stream = tokio::net::TcpStream::connect(format!("127.0.0.1:{}", port)).await?;

    // Send acknowledgment + continue command (checksum of 'c' = 0x63)
    stream.write_all(b"+$c#63").await?;

    // Read acknowledgment with timeout
    let mut buf = [0u8; 256];
    match tokio::time::timeout(Duration::from_secs(2), stream.read(&mut buf)).await {
        Ok(Ok(n)) => {
            tracing::debug!(port, bytes = n, "GDB continue acknowledged");
        }
        Ok(Err(e)) => {
            tracing::debug!(port, error = %e, "GDB read error (may be normal)");
        }
        Err(_) => {
            tracing::debug!(port, "GDB continue timeout (may be normal)");
        }
    }

    Ok(())
}

/// Sends a QMP quit command for graceful QEMU shutdown.
pub async fn qmp_quit(socket_path: &Path) -> Result<(), Box<dyn std::error::Error>> {
    let stream = UnixStream::connect(socket_path).await?;
    let (reader, mut writer) = stream.into_split();
    let mut reader = BufReader::new(reader);

    // Read QMP greeting
    let mut greeting = String::new();
    reader.read_line(&mut greeting).await?;

    // Send qmp_capabilities to enter command mode
    writer
        .write_all(b"{\"execute\": \"qmp_capabilities\"}\n")
        .await?;

    // Brief pause to let QEMU process the capabilities command
    tokio::time::sleep(Duration::from_millis(100)).await;

    // Send quit
    writer.write_all(b"{\"execute\": \"quit\"}\n").await?;

    tracing::debug!(path = %socket_path.display(), "Sent QMP quit");

    Ok(())
}

/// Connects to a chardev Unix socket with retry, waiting up to `timeout`.
pub async fn connect_chardev(
    socket_path: &Path,
    timeout: Duration,
) -> Result<UnixStream, Box<dyn std::error::Error>> {
    let deadline = tokio::time::Instant::now() + timeout;

    loop {
        match UnixStream::connect(socket_path).await {
            Ok(stream) => {
                tracing::debug!(path = %socket_path.display(), "Connected to chardev socket");
                return Ok(stream);
            }
            Err(_) if tokio::time::Instant::now() < deadline => {
                tokio::time::sleep(Duration::from_millis(100)).await;
            }
            Err(e) => {
                return Err(format!(
                    "Timeout connecting to chardev {}: {}",
                    socket_path.display(),
                    e
                )
                .into());
            }
        }
    }
}

/// A pipe device: the simulator creates a server socket and waits for an external
/// process to connect. Used for devices that are simulated by external tools
/// (e.g., KVMD + kvm-bridge) rather than QEMU instances.
pub struct PipeDevice {
    pub refdes: String,
    pub name: String,
    pub chardev_socket_paths: HashMap<String, PathBuf>,
}

/// Create server sockets for a pipe device and wait for clients to connect.
pub async fn create_pipe_device(
    device: &crate::config::DeviceConfig,
    socket_dir: &Path,
) -> Result<PipeDevice, Box<dyn std::error::Error>> {
    let mut chardev_socket_paths: HashMap<String, PathBuf> = HashMap::new();

    for (label, chardev_id) in &device.chardevs {
        let path = socket_dir.join(format!("{}-{}.sock", device.refdes, chardev_id));
        let _ = std::fs::remove_file(&path);
        chardev_socket_paths.insert(label.clone(), path);
    }

    tracing::info!(
        refdes = %device.refdes,
        name = %device.name,
        sockets = ?chardev_socket_paths.values().collect::<Vec<_>>(),
        "Created pipe device"
    );

    Ok(PipeDevice {
        refdes: device.refdes.clone(),
        name: device.name.clone(),
        chardev_socket_paths,
    })
}

/// Listen on a pipe device socket and accept one client connection.
pub async fn accept_pipe_client(
    socket_path: &Path,
    timeout: Duration,
) -> Result<UnixStream, Box<dyn std::error::Error>> {
    let listener = tokio::net::UnixListener::bind(socket_path)?;
    tracing::info!(path = %socket_path.display(), "Pipe socket listening, waiting for client...");

    match tokio::time::timeout(timeout, listener.accept()).await {
        Ok(Ok((stream, _addr))) => {
            tracing::info!(path = %socket_path.display(), "Pipe client connected");
            Ok(stream)
        }
        Ok(Err(e)) => Err(format!("Accept failed on {}: {}", socket_path.display(), e).into()),
        Err(_) => Err(format!(
            "Timeout waiting for client on {}",
            socket_path.display()
        )
        .into()),
    }
}
