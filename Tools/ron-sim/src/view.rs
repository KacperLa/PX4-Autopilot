use super::*;
use std::{
    io::{Read, Write},
    net::TcpListener,
    sync::Mutex,
};
pub struct Frame {
    pub g: [f64; 110],
    pub v: [f64; 9],
    pub r: Reply,
    pub late: u32,
    pub worst: u128,
    pub scenario: &'static str,
    pub hardware: bool,
    pub rt: f64,
}
pub fn start() -> Result<mpsc::SyncSender<Frame>> {
    let socket = TcpListener::bind("127.0.0.1:8876")?;
    let three = Arc::new(std::fs::read(
        "/opt/px4/ron-sim-cache/package/build/three.module.min.js",
    )?);
    let (tx, rx) = mpsc::sync_channel::<Frame>(1);
    let cache = Arc::new(Mutex::new((0u64, String::new())));
    let store = cache.clone();
    thread::spawn(move || {
        while let Ok(f) = rx.recv() {
            let r = f.r;
            let body = format!(
                r#"{{"g":{:?},"v":{:?},"u":[{},{}],"trip":{},"scenario":"{}","hil":{},"late":{},"max":{},"rt":{:.3}}}"#,
                f.g, f.v, r.right, r.left, r.trip, f.scenario, f.hardware, f.late, f.worst, f.rt
            );
            let mut c = store.lock().unwrap();
            c.0 += 1;
            c.1 = body;
        }
    });
    thread::spawn(move || {
        for mut stream in socket.incoming().flatten() {
            let cache = cache.clone();
            let three = three.clone();
            thread::spawn(move || -> std::io::Result<()> {
                stream.set_read_timeout(Some(Duration::from_secs(2)))?;
                stream.set_write_timeout(Some(Duration::from_secs(2)))?;
                stream.set_nodelay(true)?;
                let mut buf = [0; 2048];
                let n = stream.read(&mut buf)?;
                let path = String::from_utf8_lossy(&buf[..n]);
                let (kind, data): (&str, &[u8]) = match path.split_whitespace().nth(1) {
                    Some("/") => ("text/html; charset=utf-8", include_bytes!("../index.html")),
                    Some("/three.js") => ("text/javascript", &three),
                    Some("/live") => {
                        stream.write_all(b"HTTP/1.1 200 OK\r\nContent-Type: text/event-stream\r\nCache-Control: no-store\r\n\r\n")?;
                        let mut seen = 0;
                        loop {
                            let (seq, json) = cache.lock().unwrap().clone();
                            if seen != seq {
                                seen = seq;
                                writeln!(stream, "data: {json}\n")?;
                            }
                            thread::sleep(Duration::from_millis(12));
                        }
                    }
                    _ => {
                        return stream
                            .write_all(b"HTTP/1.1 404 Not Found\r\nContent-Length: 0\r\n\r\n");
                    }
                };
                write!(
                    stream,
                    "HTTP/1.1 200 OK\r\nContent-Type: {kind}\r\nContent-Length: {}\r\nConnection: close\r\n\r\n",
                    data.len()
                )?;
                stream.write_all(data)
            });
        }
    });
    Ok(tx)
}
