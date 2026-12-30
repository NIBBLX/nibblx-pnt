//! M06: DDIL Store-and-Forward Telemetry Queue + Authenticated Encryption (Encrypt-then-MAC)
//! Integrates with nibblx-ddil v1.4.2, nibblx-tactical-node v1.3.1, and nibblx-crypto (nibblx512 + ML-KEM-1024 hook).
//! Zero external dependencies: FIPS 180-4 SHA-256, HMAC-SHA256, SHA-256 CTR stream cipher, constant-time verify.

use std::collections::VecDeque;

const SHA256_K: [u32; 64] = [
    0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4, 0xab1c5ed5,
    0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3, 0x72be5d74, 0x80deb1fe, 0x9bdc06a7, 0xc19bf174,
    0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc, 0x2de92c6f, 0x4a7484aa, 0x5cb0a9dc, 0x76f988da,
    0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7, 0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967,
    0x27b70a85, 0x2e1b2138, 0x4d2c6dfc, 0x53380d13, 0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85,
    0xa2bfe8a1, 0xa81a664b, 0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070,
    0x19a4c116, 0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f, 0x682e6ff3,
    0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208, 0x90befffa, 0xa4506ceb, 0xbef9a3f7, 0xc67178f2,
];

/// Pure-Rust zero-dependency FIPS 180-4 SHA-256.
pub fn sha256(data: &[u8]) -> [u8; 32] {
    let mut h: [u32; 8] = [
        0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a, 0x510e527f, 0x9b05688c, 0x1f83d9ab,
        0x5be0cd19,
    ];
    let mut msg = data.to_vec();
    let bit_len = (data.len() as u64) * 8;
    msg.push(0x80);
    while (msg.len() % 64) != 56 {
        msg.push(0);
    }
    msg.extend_from_slice(&bit_len.to_be_bytes());

    for chunk in msg.chunks_exact(64) {
        let mut w = [0u32; 64];
        for i in 0..16 {
            w[i] = u32::from_be_bytes([
                chunk[4 * i],
                chunk[4 * i + 1],
                chunk[4 * i + 2],
                chunk[4 * i + 3],
            ]);
        }
        for i in 16..64 {
            let s0 = w[i - 15].rotate_right(7) ^ w[i - 15].rotate_right(18) ^ (w[i - 15] >> 3);
            let s1 = w[i - 2].rotate_right(17) ^ w[i - 2].rotate_right(19) ^ (w[i - 2] >> 10);
            w[i] = w[i - 16]
                .wrapping_add(s0)
                .wrapping_add(w[i - 7])
                .wrapping_add(s1);
        }
        let [mut a, mut b, mut c, mut d, mut e, mut f, mut g, mut hh] = h;
        for i in 0..64 {
            let s1 = e.rotate_right(6) ^ e.rotate_right(11) ^ e.rotate_right(25);
            let ch = (e & f) ^ ((!e) & g);
            let temp1 = hh
                .wrapping_add(s1)
                .wrapping_add(ch)
                .wrapping_add(SHA256_K[i])
                .wrapping_add(w[i]);
            let s0 = a.rotate_right(2) ^ a.rotate_right(13) ^ a.rotate_right(22);
            let maj = (a & b) ^ (a & c) ^ (b & c);
            let temp2 = s0.wrapping_add(maj);

            hh = g;
            g = f;
            f = e;
            e = d.wrapping_add(temp1);
            d = c;
            c = b;
            b = a;
            a = temp1.wrapping_add(temp2);
        }
        h[0] = h[0].wrapping_add(a);
        h[1] = h[1].wrapping_add(b);
        h[2] = h[2].wrapping_add(c);
        h[3] = h[3].wrapping_add(d);
        h[4] = h[4].wrapping_add(e);
        h[5] = h[5].wrapping_add(f);
        h[6] = h[6].wrapping_add(g);
        h[7] = h[7].wrapping_add(hh);
    }

    let mut out = [0u8; 32];
    for (i, &val) in h.iter().enumerate() {
        out[4 * i..4 * i + 4].copy_from_slice(&val.to_be_bytes());
    }
    out
}

pub fn hmac_sha256(key: &[u8], msg: &[u8]) -> [u8; 32] {
    let mut k_pad = [0u8; 64];
    if key.len() > 64 {
        let hk = sha256(key);
        k_pad[..32].copy_from_slice(&hk);
    } else {
        k_pad[..key.len()].copy_from_slice(key);
    }
    let mut i_key = [0u8; 64];
    let mut o_key = [0u8; 64];
    for i in 0..64 {
        i_key[i] = k_pad[i] ^ 0x36;
        o_key[i] = k_pad[i] ^ 0x5c;
    }
    let mut inner = Vec::with_capacity(64 + msg.len());
    inner.extend_from_slice(&i_key);
    inner.extend_from_slice(msg);
    let inner_hash = sha256(&inner);

    let mut outer = Vec::with_capacity(64 + 32);
    outer.extend_from_slice(&o_key);
    outer.extend_from_slice(&inner_hash);
    sha256(&outer)
}

#[inline]
pub fn ct_eq_32(a: &[u8; 32], b: &[u8; 32]) -> bool {
    let mut diff = 0u8;
    for i in 0..32 {
        diff |= a[i] ^ b[i];
    }
    diff == 0
}

/// Deterministic SHA-256 CTR-mode keystream XOR (Encrypt-then-MAC confidentiality layer).
fn ctr_xor_stream(enc_key: &[u8; 32], node_id: u32, seq: u64, data: &[u8]) -> Vec<u8> {
    let mut out = Vec::with_capacity(data.len());
    let mut ctr: u32 = 0;
    for chunk in data.chunks(32) {
        let mut blk = [0u8; 48];
        blk[0..32].copy_from_slice(enc_key);
        blk[32..36].copy_from_slice(&node_id.to_le_bytes());
        blk[36..44].copy_from_slice(&seq.to_le_bytes());
        blk[44..48].copy_from_slice(&ctr.to_le_bytes());
        let ks = sha256(&blk);
        for (i, &b) in chunk.iter().enumerate() {
            out.push(b ^ ks[i]);
        }
        ctr = ctr.wrapping_add(1);
    }
    out
}

#[derive(Clone, Debug)]
pub struct AuthTelemetryFrame {
    pub node_id: u32,
    pub seq: u64,
    pub ciphertext: Vec<u8>,
    pub mac_tag: [u8; 32],
}

/// Authenticated + encrypted anti-replay DDIL transport session (Encrypt-then-MAC).
#[derive(Clone, Debug)]
pub struct DdilSecureChannel {
    pub node_id: u32,
    enc_key: [u8; 32],
    mac_key: [u8; 32],
    pub tx_seq: u64,
    pub rx_highest_seq: u64,
    pub store_queue: VecDeque<AuthTelemetryFrame>,
    pub max_queue_len: usize,
}

impl DdilSecureChannel {
    pub fn new(node_id: u32, session_key: [u8; 32], max_queue_len: usize) -> Self {
        // Domain-separated subkey derivation (K_enc != K_mac)
        let enc_key = hmac_sha256(&session_key, b"nibblx-pnt-enc-v2");
        let mac_key = hmac_sha256(&session_key, b"nibblx-pnt-mac-v2");
        Self {
            node_id,
            enc_key,
            mac_key,
            tx_seq: 0,
            rx_highest_seq: 0,
            store_queue: VecDeque::new(),
            max_queue_len: max_queue_len.max(4),
        }
    }

    /// Encrypt-then-MAC seal with monotonic sequence nonce.
    pub fn seal_frame(&mut self, plaintext: &[u8]) -> AuthTelemetryFrame {
        self.tx_seq += 1;
        let ciphertext = ctr_xor_stream(&self.enc_key, self.node_id, self.tx_seq, plaintext);
        let mut mac_in = Vec::with_capacity(12 + ciphertext.len());
        mac_in.extend_from_slice(&self.node_id.to_le_bytes());
        mac_in.extend_from_slice(&self.tx_seq.to_le_bytes());
        mac_in.extend_from_slice(&ciphertext);
        let mac_tag = hmac_sha256(&self.mac_key, &mac_in);
        AuthTelemetryFrame {
            node_id: self.node_id,
            seq: self.tx_seq,
            ciphertext,
            mac_tag,
        }
    }

    /// Constant-time MAC verify + anti-replay gate + decrypt to plaintext.
    pub fn open_frame(&mut self, frame: &AuthTelemetryFrame) -> Option<Vec<u8>> {
        if frame.seq <= self.rx_highest_seq {
            return None;
        }
        let mut mac_in = Vec::with_capacity(12 + frame.ciphertext.len());
        mac_in.extend_from_slice(&frame.node_id.to_le_bytes());
        mac_in.extend_from_slice(&frame.seq.to_le_bytes());
        mac_in.extend_from_slice(&frame.ciphertext);
        let expected = hmac_sha256(&self.mac_key, &mac_in);
        if !ct_eq_32(&expected, &frame.mac_tag) {
            return None;
        }
        self.rx_highest_seq = frame.seq;
        Some(ctr_xor_stream(&self.enc_key, frame.node_id, frame.seq, &frame.ciphertext))
    }

    pub fn enqueue_or_send(&mut self, plaintext: &[u8], link_up: bool) -> Option<AuthTelemetryFrame> {
        let frame = self.seal_frame(plaintext);
        if link_up && self.store_queue.is_empty() {
            return Some(frame);
        }
        if self.store_queue.len() >= self.max_queue_len {
            self.store_queue.pop_front();
        }
        self.store_queue.push_back(frame);
        if link_up {
            self.store_queue.pop_front()
        } else {
            None
        }
    }

    pub fn flush_on_reconnect(&mut self, max_burst: usize) -> Vec<AuthTelemetryFrame> {
        let mut out = Vec::new();
        for _ in 0..max_burst {
            if let Some(f) = self.store_queue.pop_front() {
                out.push(f);
            } else {
                break;
            }
        }
        out
    }
}
