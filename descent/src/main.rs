//! Desktop host. One simulation per host, paced by the player's worker.
use edge_descent::Run;
use std::{io::{self, BufRead, BufReader, Write}, net::{TcpListener,TcpStream},sync::{Arc,Mutex},time::Duration};

fn serve(stream: TcpStream, game: Arc<Mutex<Option<Run>>>, addr: String) -> io::Result<()> {
    stream.set_read_timeout(Some(Duration::from_secs(15)))?;
    stream.set_nodelay(true)?;
    let mut reader=BufReader::new(stream);
    loop {
        let mut line=String::new();
        if reader.read_line(&mut line)? == 0 {return Ok(())}
        let mut host=false;
        let mut control=false;
        loop {
            let mut field=String::new();
            if reader.read_line(&mut field)? == 0 {return Ok(())}
            if field.trim().is_empty(){break}
            let f=field.trim().to_ascii_lowercase();
            host |= f==format!("host: {addr}");
            control |= f=="x-edge: play";
        }
        if !host {return Ok(())}
        let mut data=Vec::new();
        let mut mime="text/html";
        if line.starts_with("GET / ") {
            data.extend_from_slice(include_bytes!("../web/index.html"));
        } else if control && line.starts_with("GET /tick?") {
            mime="application/octet-stream";
            let fields: Vec<_>=line[10..].split_ascii_whitespace().next().unwrap_or("").split(',').filter_map(|v| v.parse::<f64>().ok().filter(|x| x.is_finite())).collect();
            let [n,e,y,s,assist]=fields[..] else {return Ok(())};
            let mut state=game.lock().unwrap();
            if n==0. { *state=Run::start().ok() }
            if let Some(run)=state.as_mut() {
                run.assist = assist != 0.;
                match run.tick((n as usize).clamp(1,24),e,y,s) {
                    Ok(())=> for x in run.frame {data.extend_from_slice(&x.to_le_bytes())},
                    Err(err)=>eprintln!("{err}"),
                }
            }
        } else {return Ok(())}
        let out=reader.get_mut();
        write!(out,"HTTP/1.1 200 OK\r\nContent-Type: {mime}\r\nCache-Control: no-store\r\nContent-Length: {}\r\n\r\n",data.len())?;
        out.write_all(&data)?;
    }
}
fn main() -> io::Result<()> {
    // SAFETY: Windows supports environment mutation here, before spawning threads.
    #[cfg(windows)]
    if std::env::var_os("EDGE_THREADS").is_none() {
        unsafe { std::env::set_var("EDGE_THREADS","1") }
    }
    let listener=TcpListener::bind("127.0.0.1:0")?;
    let addr=listener.local_addr()?.to_string();
    let url=format!("http://{addr}/");
    println!("EDGE   /   First Descent\nOpen {url}\nKeep this window open to ski. Ctrl+C quits.");
    #[cfg(windows)]
    let _=std::process::Command::new("cmd").args(["/c","start","",&url]).spawn();
    let game=Arc::new(Mutex::new(None));
    for stream in listener.incoming().flatten(){
        let game=game.clone();
        let addr=addr.clone();
        std::thread::spawn(move || {let _=serve(stream,game,addr);});
    }
    Ok(())
}
