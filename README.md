# Shapetalk

A shared 3D space where you talk, an AI builds in real time, and you can pick up, squeeze and play with what it made.

![3D model of the gloves](images/gloves.png)

> **Early stage.** Nothing here has been built or worn. The gloves and firmware have only run in simulation. Have someone experienced check the design and wiring before you build or wear anything.

## What's here

| # | Folder | What it is | How far it's been checked |
|---|---|---|---|
| 1 | [`client`](client) | Python client for the glove, over USB | Run against a simulated glove |
| 2 | [`firmware`](firmware) | ESP32 firmware for one glove, plus its simulator | Simulator checks only. Not compiled for or run on a real ESP32 |
| 3 | [`glove`](glove) | Print files, STEP model, CAD source and [build guide](glove/BUILD.md) | Estimated strength checks on the 3D model. Not printed |
| 4 | [`squeeze-lab`](squeeze-lab) | Browser demo: choose how a part should feel and get its wall thickness | Hand-formula estimates. Not compared with real prints |

## How the glove works

- A line from each fingertip winds onto a small spool on the back of the hand.
- A hobby servo tightens a cord wrapped round that spool, so the finger meets resistance as it closes. How hard it pulls sets whether an object feels solid or squishy.
- A coin motor in each fingertip clicks on contact.
- The glove can only resist your fingers. It can't push them open or show weight.
- Parts cost about $91 a pair before shipping. More than half of that is estimated.

## Try it

**Squeeze lab, no hardware needed:** download the repo and open `squeeze-lab/index.html` in Chrome.

**Firmware simulator, Linux with g++:**

```
cd firmware/test
g++ -std=c++17 -O2 -Imock -I. tests.cpp -o tests && ./tests
```

**A real glove, once you've built one:**

```
pip install pyserial
python client/glove.py --demo
```

## Roadmap

1. Compare existing tools for voice to 3D, real-time physics, hand tracking and haptic gloves, and reuse what fits.
2. Build and test one finger of the glove.
3. Check Squeeze lab's stiffness estimates against printed parts.
4. Connect voice, AI building and touch in one space.

## Credits

The firmware can also speak the serial format used by [OpenGloves](https://github.com/LucidVR/opengloves-driver). [LucidGloves](https://github.com/LucidVR/lucidgloves) is the established open-source force-feedback glove, and worth a look before building this one.
