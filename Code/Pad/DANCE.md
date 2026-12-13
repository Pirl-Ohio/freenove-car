# Dance plan: record moves, chain them live to the beat

Goal: teach the car short **moves**, combine them into **dance moves**, and perform those live to music by chaining
them on the beat, like launching clips in Ableton. Agreed with the owner 2026-12-13; to be built after video recording.

Terms (the owner's):
- **Move**: any recorded movement sequence (a spin, a strafe step, a head nod, a wiggle). The raw building block.
- **Dance move**: moves added together. Both ways:
  - **in sequence** (step left, then spin, then nod), and
  - **layered** (a head nod over a strafe: the body does one move, the head another). Each move records which
    parts it uses (wheels, head, horn / lights), so layers combine cleanly; where two layers use the same part at
    the same time, the later layer wins for that part.
- **Routine**: a saved chain of dance moves (for a whole song).

## Moves
A move is a short recording of the controls (drive, strafe, turn, head pan / tilt, horn, lights) sampled each
tick, plus its **beat points**: where the beats fall inside it. Beat points let a move be stretched or squeezed to
any tempo (piecewise between beat points, so accents such as a spin or a head nod land exactly on the beat).

### Recording ("record moves" mode, from the full menu)
- Drive as usual. **Square** (car pad: X) marks a beat each time it's pressed: tap it in rhythm while moving.
- A Square press is also a **boundary**: dance a step, press, the next step, press... one take becomes a series of
  moves, each starting on a beat.
- No presses: beat points are found automatically where a motion starts, stops or reverses (re-record with presses
  to correct them).
- Each move is saved on the car (e.g. `~/.config/freenove/moves/<n>.json`) with a slot, a name ("Move 3", renamable)
  and its length in beats. Moves can be deleted / re-recorded from the menu.

## Building dance moves (from the full menu)
- Pick moves from the library and place them in sequence and / or in layers on a beat grid (a simple editor on the
  TV: rows = layers, columns = beats; the pad moves the cursor and adds / removes moves). Saved with a name and a
  slot. A move can also be used directly as a dance move on its own.

## Performing live ("dance" mode)
- Pick a tempo (tap tempo, or a song from the NAS library: the hub detects its tempo and beat grid) and the car
  follows a **beat clock** the hub sends it (tempo + the time of a beat, refreshed regularly; the hub's audio output
  delay through the receiver is compensated, adjustable).
- **Dance moves on buttons:** face buttons + D-pad = 8 slots, L1 held = a second bank of 8. The screen shows them.
- **Pressing a slot starts that dance move on the next beat**; pressing another while one plays **queues** it to
  start when the current one ends, so they always chain on the beat. Launch quantisation: next beat / half bar / bar.
- Loop a move or a chain; a routine (a saved chain) can be replayed to a whole song.

## Music
- NAS library (mpd / Kodi files): the hub analyses tempo and beats (e.g. aubio) and starts the song itself, so it
  knows exactly when beat one is.
- Spotify / AirPlay: the hub can't analyse what it doesn't decode; use tap tempo.

## Safety
- Any stick or trigger movement stops the dance at once and hands control back.
- The server's watchdog stays on (the moves are sent like any driving); dance moves have their own speed cap.
- No position sensing: moves drift over repetitions (mecanum slip). Routines that return to where they started
  stay roughly in place; the planned ceiling camera would fix drift for real.

## On screen (the owner's rule: everything explains itself)
- A "RECORDING MOVES" frame with the steps, a beat flash on each Square press, the move count.
- In dance mode: the slots with move names, the beat (a pulsing bar counter), what's playing and what's queued,
  and how to stop.

## Stages
1. Record moves (with tapped / detected beat points), the library, play a move from the menu at a fixed tempo.
2. Dance moves: the sequence / layer editor; live chaining of dance moves on buttons with launch quantisation and a
   click track.
3. Songs from the NAS library with beat detection; saved routines.
