"""The sounds of the robot: its names and lengths, with tones of our own. The control panel plays them.

On a real Ned2, get_sounds() also lists the sounds that were loaded onto it with NiryoStudio. The simulator has only the
built-in ones. Niryo's recordings are not part of this repository.
"""
C, D, E, G, A, C2, E2, G2 = 523, 587, 659, 784, 880, 1047, 1319, 1568

# name: (seconds, tones [Hz, when, how long]). The names and lengths are those of Niryo's software.
SOUNDS = {
    "error.wav": (1.5, [[311, 0.0, 0.35], [233, 0.4, 0.8]]),
    "warn.wav": (2.1, [[A, 0.0, 0.25], [A, 0.5, 0.25], [A, 1.0, 0.6]]),
    "ready.wav": (2.4, [[C, 0.0, 0.3], [E, 0.3, 0.3], [G, 0.6, 0.3], [C2, 0.9, 1.2]]),
    "connected.wav": (2.4, [[G, 0.0, 0.3], [C2, 0.35, 1.0]]),
    "disconnected.wav": (1.0, [[C2, 0.0, 0.3], [G, 0.35, 0.5]]),
    "calibration.wav": (3.0, [[C, 0.0, 0.4], [G, 0.5, 0.4], [C, 1.0, 0.4], [G, 1.5, 1.2]]),
    "reboot.wav": (3.5, [[C2, 0.0, 0.4], [G, 0.5, 0.4], [C, 1.0, 0.6], [G, 2.0, 0.4], [C2, 2.5, 0.8]]),
    "learning_trajectory.wav": (1.1, [[E2, 0.0, 0.2], [G2, 0.25, 0.6]]),
    "stop.wav": (7.1, [[G, 0.0, 1.0], [E, 1.2, 1.0], [D, 2.4, 1.0], [C, 3.6, 3.0]]),
    "booting.wav": (121.0, [[note, 0.5 * n, 0.9] for n, note in enumerate([C, E, G, C2, G, E, C, D, G, A, G, D] * 20)]),
}
LANGUAGES = ("en-US", "fr-FR", "es-ES", "zh-CN", "pt-PT")       # language=0 … 4 in say()


def speaking_time(text):
    return 0.6 + 0.07 * len(text)
