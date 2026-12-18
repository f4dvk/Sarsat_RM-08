import sys, numpy as np
mode, snr = sys.argv[1], float(sys.argv[2])
fs = 8000
rng = np.random.default_rng(int(sys.argv[3]) if len(sys.argv) > 3 else 1)
if mode == 'cw':
    M = {'A':'.-','B':'-...','C':'-.-.','D':'-..','E':'.','F':'..-.','G':'--.','H':'....','I':'..','J':'.---','K':'-.-','L':'.-..','M':'--','N':'-.','O':'---','P':'.--.','Q':'--.-','R':'.-.','S':'...','T':'-','U':'..-','V':'...-','W':'.--','X':'-..-','Y':'-.--','Z':'--..','0':'-----','1':'.----','2':'..---','3':'...--','4':'....-','5':'.....','6':'-....','7':'--...','8':'---..','9':'----.','/':'-..-.','?':'..--..'}
    text = sys.argv[4] if len(sys.argv) > 4 else 'CQ CQ DE F4XYZ F4XYZ PSE K'
    wpm = float(sys.argv[5]) if len(sys.argv) > 5 else 20.0
    dot = 1.2 / wpm
    key = [0] * int(1.0 * fs)
    for w in text.split(' '):
        for ci, ch in enumerate(w):
            for ei, el in enumerate(M[ch]):
                key += [1] * int((dot if el == '.' else 3 * dot) * fs)
                key += [0] * int(dot * fs)
            key += [0] * int(2 * dot * fs)
        key += [0] * int(4 * dot * fs)
    key += [0] * int(1.0 * fs)
    k = np.array(key, dtype=float)
    # soft edges 5 ms
    w = np.ones(40) / 40; k = np.convolve(k, w, 'same')
    t = np.arange(len(k)) / fs
    sig = k * np.sin(2 * np.pi * 650 * t)
    bw = 500.0
else:
    LT = {'E':1,'A':3,' ':4,'S':5,'I':6,'U':7,'D':9,'R':10,'J':11,'N':12,'F':13,'C':14,'K':15,'T':16,'Z':17,'L':18,'W':19,'H':20,'Y':21,'P':22,'Q':23,'O':24,'B':25,'G':26,'M':28,'X':29,'V':30,'\n':2}
    FG = {'3':1,'-':3,'8':6,'7':7,'4':10,',':12,'5':16,'2':19,'6':21,'0':22,'1':23,'9':24,'?':25,'.':28,'/':29}
    text = sys.argv[4] if len(sys.argv) > 4 else 'RYRYRY CQ CQ DE F4XYZ F4XYZ 599 73 K\n'
    codes = [31]; fig = False
    for ch in text:
        if ch in FG:
            if not fig: codes.append(27); fig = True
            codes.append(FG[ch])
        else:
            if fig and ch != ' ': codes.append(31); fig = False
            codes.append(LT[ch])
    lsb = len(sys.argv) > 5 and sys.argv[5] == 'lsb'
    fmark, fspace = (2125, 2295) if lsb else (2295, 2125)
    spb = fs / 45.45
    bits = [1] * int(1.0 * 45.45)
    for c in codes:
        bits += [0] + [(c >> i) & 1 for i in range(5)] + [1, 1]   # 2 stop bits (1.5 typical)
    bits += [1] * 45
    n = int(len(bits) * spb)
    idx = (np.arange(n) / spb).astype(int)
    f = np.where(np.array(bits)[idx] == 1, fmark, fspace)
    ph = 2 * np.pi * np.cumsum(f) / fs
    sig = np.sin(ph)
    bw = 500.0
# noise: SNR in bw: signal power 0.5
sigma = np.sqrt(0.5 / 10 ** (snr / 10) * (fs / 2) / bw)
x = 1208 + 300 * (sig + sigma * rng.standard_normal(len(sig)))
sys.stdout.buffer.write(np.clip(x, 0, 4095).astype(np.int16).tobytes())
