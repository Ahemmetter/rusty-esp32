// creates the wspr message and tone pattern following https://swharden.com/software/FSKview/wspr/
use super::*;
use super::gps::maidenhead;
use super::radio::Radio;
use esp_hal::{i2c::master::I2c, Blocking};

pub const CALLSIGN: &str = "5Q2AX";
pub const TX_POWER_DBM: u8 = 13; //only those ending in 0, 3, or 7 are allowed
// symbol period 8192/12000 s
fn symbol_end_us(i: usize) -> u64 { (i as u64 + 1) * 8192 * 1_000_000 / 12000 }
// tone offset in mHz for symbol value s (0..=3), rounded to nearest (not truncated)
fn tone_offset_mhz(s: u8) -> u64 { (s as u64 * 12_000_000 + 4096) / 8192 }


pub const WSPR_DIAL_HZ: u64 = 14_095_600;
pub const WSPR_AUDIO_HZ: u64 = 1500;

#[embassy_executor::task]
pub async fn scheduler_task(i2c: I2c<'static, Blocking>) {
    let mut radio = Radio::new(i2c, WSPR_DIAL_HZ + WSPR_AUDIO_HZ).unwrap();
    let base_mhz = (WSPR_DIAL_HZ + WSPR_AUDIO_HZ) * 1000;
    let mut slot: u32 = 0;

    loop {
        let fix: GpsFix = { GPS.lock().await.clone() };
        if !fix.valid {
            Timer::after(Duration::from_secs(1)).await;
            continue;
        }

        // encode before waiting, so serial prints don't delay the start
        let grid = maidenhead(fix.clone());
        let Some(message) = build_message(CALLSIGN, &grid, TX_POWER_DBM) else {
            Timer::after(Duration::from_secs(1)).await;   // never spin without an await
            continue;
        };
        let symbols = sync(interleave(convolve(message)));

        // the wait ends at hh:mm:01 (fix age includes the encoding time)
        let age = fix.stamp.map(|s| s.elapsed()).unwrap_or(Duration::from_secs(0));
        let wait = until_next_even_minute(&fix)
            .checked_sub(age)
            .unwrap_or(Duration::from_secs(0));
        Timer::after(wait).await;

        slot += 1;
        if slot % 2 != 0 { continue; }   // transmit every 4th minute

        let t0 = Instant::now();
        for (i, &s) in symbols.iter().enumerate() {
            radio.set_freq_millihz(base_mhz + tone_offset_mhz(s)).ok();
            if i == 0 { radio.enable(true).ok(); }   // enable only after the first tone is set
            Timer::at(t0 + Duration::from_micros(symbol_end_us(i))).await;
        }
        radio.enable(false).ok();
    }
}

// message (50 bit): callsign (padded to 28 bit) + maidenhead (15 bit) + power in dBm (7 bit)
pub fn build_message(callsign: &str, locator: &str, power: u8) -> Option<[u8; 50]> {
    let mut message = [0 as u8; 50]; // this will hold the plain wspr message (before FEC etc)

    let cs = callsign.as_bytes(); //parse the callsign
    let ml = locator.as_bytes(); //parse the locator
    let mut m = [b' '; 10]; // create an array, 10 spaces long (6 for the callsign, 4 for the locator)
    if cs.len() < 3 || cs.len() > 6 || ml.len() < 4 {
        return None;
    }

    let spaces = if cs[1].is_ascii_digit() { 1 } else { 0 }; // 3rd character must be a number, find out how many spaces to add in front

    for i in 0..cs.len() {
        m[spaces + i] = cs[i].to_ascii_uppercase();
    }

    for i in 0..4 {
        m[6 + i] = ml[i].to_ascii_uppercase();
    }

    // callsign (28 bits)
    let mut callsign_encoded: u32 = encode(m[0]);
    callsign_encoded = callsign_encoded * 36 + encode(m[1]);
    callsign_encoded = callsign_encoded * 10 + encode(m[2]);
    callsign_encoded = callsign_encoded * 27 + encode(m[3]) - 10;
    callsign_encoded = callsign_encoded * 27 + encode(m[4]) - 10;
    callsign_encoded = callsign_encoded * 27 + encode(m[5]) - 10;

    // locator (15 bits): F1 (A-R -> 0..17), F2 (A-R -> 0..17), G1 (0..9), G2 (0..9)
    let f1 = encode(m[6]).saturating_sub(10);
    let f2 = encode(m[7]).saturating_sub(10);
    let g1 = encode(m[8]);
    let g2 = encode(m[9]);
    let locator_encoded: u32 = (179-10 * f1 - g1) * 180 + 10 * f2 + g2;//((f1 * 18 + f2) * 10 + g1) * 10 + g2;

    // power (7 bits)
    let power_encoded: u32 = locator_encoded * 128 + power as u32 + 64;

    println!("Callsign: {}", callsign_encoded);
    println!("Locator and power: {}", power_encoded);

    for i in 0..28 {
        message[i] = ((callsign_encoded >> (27 - i)) & 1) as u8;
    }

    for i in 0..22 {
        message[28 + i] = ((power_encoded >> (21 - i)) & 1) as u8;
    }
    println!("{:?}", message);
    Some(message)
}

fn encode(character: u8) -> u32 {
    // takes in an ascii character (u8), converts it to the required wspr value, and puts into a u32
    match character {
        b'0'..=b'9' => (character - b'0') as u32,
        b'A'..=b'Z' => (character - b'A') as u32 + 10,
        b' ' => 36,
        _ => 36,
    }
}

fn until_next_even_minute(fix: &GpsFix) -> Duration {
    // Seconds elapsed in the current 2-minute (120 s) WSPR slot
    let even_min_offset: u64 = if fix.utc_m % 2 == 0 { 0 } else { 60 };
    let elapsed_in_slot: u64 = even_min_offset + u64::from(fix.utc_s);

    // Target offset inside the 120 s cycle (e.g., 1 s into the next even minute)
    let target_offset: u64 = 121;
    let wait_secs: u64 = if elapsed_in_slot < target_offset {
        target_offset - elapsed_in_slot
    } else {
        120 - (elapsed_in_slot - target_offset)
    };

    Duration::from_secs(wait_secs)
}

fn bits<const N: usize>(s: &str) -> [u8; N] {
    let b = s.as_bytes();
    assert_eq!(b.len(), N);          // catches typos in the expected string
    let mut out = [0u8; N];
    for i in 0..N {
        out[i] = b[i] - b'0';
    }
    out
}

pub fn self_test() {
    let r = build_message("5Q2AX", "JO65", 37).unwrap();
    let expected: u64 = 0b00100110101101001110111100010111010111011011100101;
    println!("build_message with 5Q2AX/JO65/37: {:?} (expect Some((40586993, 1930981)))", r);
    let mut got: u64 = 0;
    for i in 0..50 {
        got = (got << 1) | r[i] as u64;   // pack the bit array, MSB first
    }
    println!("self_test: {}", if got == expected { "PASS" } else { "FAIL" });

    let convolved_message = convolve(r);
    let interleaved_message = interleave(convolved_message);
    let synced_message = sync(interleaved_message);
    println!("self_test 5Q2AX/JO65/37: {:?} (expect 000011010111000001111011000111010011110110101110111011110100101110000000000011110011111111000101110100111111111110000011011001100000110000100001101010001101001111)", convolved_message);
    println!("self_test 5Q2AX/JO65/37: {:?} (expect 000101001001110101100100010010100111011001101001101011001000101101001111001000000110110011000111111101010110100010100100101011010110111101110001110011011011111111)", interleaved_message);
    println!("self_test 5Q2AX/JO65/37: {:?} (expect 000101001001110101100100010010100111011001101001101011001000101101001111001000000110110011000111111101010110100010100100101011010110111101110001110011011011111111)", synced_message);
    
    assert_eq!(r,bits::<50>("00100110101101001110111100010111010111011011100101"));
    println!("message ok");
    assert_eq!(convolved_message,bits::<162>("000011010111000001111011000111010011110110101110111011110100101110000000000011110011111111000101110100111111111110000011011001100000110000100001101010001101001111"));
    println!("convolution ok");
    assert_eq!(interleaved_message,bits::<162>("000101001001110101100100010010100111011001101001101011001000101101001111001000000110110011000111111101010110100010100100101011010110111101110001110011011011111111"));
    println!("interleaving ok");
    assert_eq!(synced_message,bits::<162>("110202003002331202300301131020200232032102202012312033012001303202013232103010010230330023101232223202021221201130310211212023130220232302330002220132123122233222"));
    println!("syncing ok");
    }


pub fn convolve(raw: [u8; 50]) -> [u8; 162] {
    const CODE1: u32 = 0xF2D05351;
    const CODE2: u32 = 0xE4613C47;

    let mut out = [0u8; 162]; //contains the result after convolution
    let mut reg: u32 = 0; //register that will be populated step by step from the right (LSB)

    for i in 0..81 {
        let bit = if i < 50 { raw[i] } else { 0 }; // first add 31 zeros to the end of the 50-bit message
        reg = (reg << 1) | bit as u32;              // then put the MSB from "bit" into the LSB of reg

        out[2 * i]     = ((reg & CODE1).count_ones() & 1) as u8; // parity = popcount mod 2
        out[2 * i + 1] = ((reg & CODE2).count_ones() & 1) as u8;
    }
    return out
}

pub fn interleave(input: [u8; 162]) -> [u8; 162] {
    // function to spread out adjacent bits
    let mut out = [0u8; 162];
    let mut p = 0;

    for i in 0..=255u8 {
        let j = i.reverse_bits() as usize; //reverse the bits of the index
        if j < 162 {
            out[j] = input[p]; //if the reversed index is smaller than 162, put the current bit into this position
            p += 1;
            if p == 162 {break;}
        }
    }
    return out
}

const SYNCVECTOR: [u8; 162] = [1,1,0,0,0,0,0,0,1,0,0,0,1,1,1,0,0,0,1,0,0,1,0,1,1,1,1,0,0,0,0,0,0,0,1,0,0,1,0,1,0,0,0,0,0,0,1,0,1,1,0,0,1,1,0,1,0,0,0,1,1,0,1,0,0,0,0,1,1,0,1,0,1,0,1,0,1,0,0,1,0,0,1,0,1,1,0,0,0,1,1,0,1,0,1,0,0,0,1,0,0,0,0,0,1,0,0,1,0,0,1,1,1,0,1,1,0,0,1,1,0,1,0,0,0,1,1,1,0,0,0,0,0,1,0,1,0,0,1,1,0,0,0,0,0,0,0,1,1,0,1,0,1,1,0,0,0,1,1,0,0,0];
pub fn sync(input: [u8; 162]) -> [u8; 162] {
    let mut symbol = [0u8; 162];
    for i in 0..162 {
        symbol[i] = SYNCVECTOR[i] + 2 * input[i]; //this makes each symbol vary between 0 and 3
    }
    return symbol
}