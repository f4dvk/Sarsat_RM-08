import wave, sys, numpy as np
w = wave.open(sys.argv[1]); fs = w.getframerate()
x = np.frombuffer(w.readframes(w.getnframes()), dtype=np.int16).astype(np.float64)
amp = float(sys.argv[2]) if len(sys.argv) > 2 else 800.0
# resample to 12800 Hz (FFT method)
n2 = int(round(len(x) * 12800 / fs))
X = np.fft.rfft(x); Y = np.zeros(n2 // 2 + 1, dtype=complex); m = min(len(X), len(Y)); Y[:m] = X[:m]
y = np.fft.irfft(Y, n2) * (n2 / len(x))
y = y / (np.max(np.abs(y)) + 1e-9) * amp
pad = np.zeros(int(12800 * 2.0))
out = np.concatenate([y, pad]) + 1208
sys.stdout.buffer.write(np.clip(out, 0, 4095).astype(np.int16).tobytes())
