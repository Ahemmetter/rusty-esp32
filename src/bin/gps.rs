use super::*;

#[embassy_executor::task]
pub async fn task(mut uart: Uart<'static, Async>) {
    let mut line: heapless::Vec<u8, 100> = heapless::Vec::new();
    let mut buf = [0u8; 32];
    
    loop {
        let n = uart.read_async(&mut buf).await.unwrap_or(0);
        for &b in &buf[..n] {
            if b == b'\n' {
                if let Ok(s) = core::str::from_utf8(&line) {
                    let s = s.trim();
                    parse_gsv(s);
                    println!("RAW: {}", s);          
                    if let Some(fix) = parse_rmc(s) {
                        *GPS.lock().await = fix.clone();
                        if fix.valid {
                            println!("FIX {:02}:{:02}:{:02} UTC  lat {:.5}  lon {:.5}",
                                fix.utc_h, fix.utc_m, fix.utc_s, fix.lat, fix.lon);
                            println!("Maidenhead: {}", maidenhead(fix));
                        } else {
                            //println!("no fix yet, UTC {:02}:{:02}:{:02}", fix.utc_h, fix.utc_m, fix.utc_s);
                        }
                        
                    }
                }
                line.clear();
            } else if line.push(b).is_err() {
                line.clear(); // overflow -> resync
            }
        }
    }
}

// $GPGSV,num_msg,msg_num,num_sv,prn,...,*CS
fn parse_gsv(s: &str) -> Option<()> {
    let body = s.split('*').next()?;
    let mut f = body.split(',');
    if !f.next()?.ends_with("GSV") { return None; }
    let _num_msg = f.next()?;
    let _msg_num = f.next()?;
    if _msg_num != "1" { return None; }
    let _num_sv = f.next()?;
    //let sv_no: u8 = sv_no_str.parse().unwrap();
    //println!("Number of satellites: {}", _num_sv);
    Some(())
}

// $GPRMC,hhmmss.ss,A,ddmm.mmmm,N,dddmm.mmmm,E,...*CS
fn parse_rmc(s: &str) -> Option<GpsFix> {
    let body = s.split('*').next()?;
    let mut f = body.split(',');
    if !f.next()?.ends_with("RMC") { return None; }
    let time = f.next()?;
    let status = f.next()?;
    let lat = f.next()?;
    let ns = f.next()?;
    let lon = f.next()?;
    let ew = f.next()?;

    let utc_h = time.get(0..2)?.parse().ok()?;
    let utc_m = time.get(2..4)?.parse().ok()?;
    let utc_s = time.get(4..6)?.parse().ok()?;

    let valid = status == "A";
    let (mut la, mut lo) = (0.0, 0.0);
    if valid {
        la = deg(lat, 2)?;
        lo = deg(lon, 3)?;
        if ns == "S" { la = -la; }
        if ew == "W" { lo = -lo; }
    }
    Some(GpsFix { valid, lat: la, lon: lo, utc_h, utc_m, utc_s, stamp: Some(Instant::now())})
}

fn deg(v: &str, deg_digits: usize) -> Option<f64> {
    let d: f64 = v.get(..deg_digits)?.parse().ok()?;
    let m: f64 = v.get(deg_digits..)?.parse().ok()?;
    Some(d + m / 60.0)
}

/// maidenhead locator from https://www.w8bh.net/grid_squares.pdf
pub fn maidenhead(coord:GpsFix) -> heapless::String<6> {
    let lon: f64 = coord.lon + 180.0; // so that they are positive
    let lat: f64 = coord.lat + 90.0;
    let mut g = heapless::String::new(); //create the string that is built up
    let _ = g.push((b'A' + (lon / 20.0) as u8) as char); // first letter (field)
    let _ = g.push((b'A' + (lat / 10.0) as u8) as char); // second letter (square)
    let _ = g.push((b'0' + ((lon % 20.0) / 2.0) as u8) as char); // third letter (2x1 degrees)
    let _ = g.push((b'0' + (lat % 10.0) as u8) as char); // fourth letter
    let _ = g.push((b'A' + ((((lon % 20.0) / 2.0) % 2.0) / (2.0/24.0)) as u8) as char); // subsquare
    let _ = g.push((b'A' + (((lat % 10.0) % 1.0) / (1.0/24.0)) as u8) as char);
    g
}