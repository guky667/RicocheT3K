"""The control table: the one place where RicocheT3K's controls (ports 2..13 and 20) are defined.

tools/build.py turns it into:
  - the control ports in src/lv2/ricochet3k.ttl
  - the MIDI CC map in src/engine.cpp (kCc)
  - the Range column and the CC table of the manual (via tools/manual.py)
The Bela-Gem-Stereo branch copies it too, with its own tools/sync_engine.py.
Change a range, default, step or CC here, run python3 tools/build.py, and every copy follows.
`build.py --check` (run by CI) fails if any copy was edited by hand.

Fields
  port, sym, name   LV2 index, symbol and name
  short             short name, used in generated comments and by the Bela Gem
  label             name in the manual's tables
  group             shift | glide | settings
  lo, hi, default   range and default value
  grid              the Dwarf knob step; 0 = a switch
  kind              'float' | 'int' | 'toggle' | 'momentary'
  cc, fine, instant MIDI CC on channel 1; fine = 14-bit LSB on CC+32; instant = no 10 ms rate limit
  steps             pprops:rangeSteps (Dwarf knob detents), or None
  unit              'st' | 'Hz' | 'ms' | 'pc' (units:pc) | 'ms_int' (whole ms) | None
  comment           rdfs:comment, or None
  range             text of the manual's Range column (HTML)
"""

C = [
    dict(port=2, sym='pitch', name='Pitch 1', short='Pitch 1', label='Pitch 1', group='shift',
         lo=-24.0, hi=24.0, default=0.0, grid=0.1, kind='float', cc=14, fine=True, instant=False,
         steps=481, unit='st', comment=None, range='&minus;24 to +24 st'),
    dict(port=3, sym='mix', name='Mix', short='Mix', label='Mix', group='shift',
         lo=0, hi=100, default=0, grid=1.0, kind='int', cc=15, fine=False, instant=False,
         steps=None, unit='pc', range='0 to 100%',
         comment='Blend from Pitch 1 (0%) to Pitch 2 (100%). In Glide mode: how much of the bent voice '
                 'replaces Pitch 1 (0% mutes the glide, 50% harmony bend, 100% full glide).'),
    dict(port=4, sym='pitch2', name='Pitch 2', short='Pitch 2', label='Pitch 2', group='shift',
         lo=-24.0, hi=24.0, default=0.0, grid=0.1, kind='float', cc=16, fine=True, instant=False,
         steps=481, unit='st', range='&minus;24 to +24 st',
         comment='Second pitch. In Glide mode, Up/Down glide from Pitch 1 by this many semitones (sign ignored).'),
    dict(port=5, sym='rise', name='Rise', short='Rise', label='Rise', group='glide',
         lo=0.0, hi=1000.0, default=150.0, grid=0.1, kind='float', cc=17, fine=True, instant=False,
         steps=None, unit='ms', comment=None, range='0 to 1000 ms'),
    dict(port=6, sym='curve', name='Curve', short='Curve', label='Curve', group='glide',
         lo=-100.0, hi=100.0, default=0.0, grid=5.0, kind='float', cc=18, fine=False, instant=False,
         steps=41, unit='pc', comment=None, range='&minus;100 to +100%'),
    dict(port=7, sym='fall', name='Fall', short='Fall', label='Fall', group='glide',
         lo=0.0, hi=1000.0, default=150.0, grid=0.1, kind='float', cc=19, fine=True, instant=False,
         steps=None, unit='ms', comment=None, range='0 to 1000 ms'),
    dict(port=8, sym='step', name='STEP', short='STEP', label='Step / Float', group='settings',
         lo=0, hi=1, default=1, grid=0.0, kind='toggle', cc=20, fine=False, instant=True,
         steps=None, unit=None, comment=None, range='toggle'),
    dict(port=9, sym='glide', name='Glide', short='GLIDE', label='Glide / Active', group='settings',
         lo=0, hi=1, default=0, grid=0.0, kind='toggle', cc=21, fine=False, instant=True,
         steps=None, unit=None, comment=None, range='toggle'),
    dict(port=10, sym='tone', name='Tone', short='Tone', label='Tone', group='settings',
         lo=1000.0, hi=20000.0, default=4000.0, grid=100.0, kind='float', cc=22, fine=True, instant=False,
         steps=191, unit='Hz', comment=None, range='1000 to 20000 Hz'),
    dict(port=11, sym='buffer', name='Buffer', short='Buffer', label='Buffer', group='settings',
         lo=12, hi=48, default=23, grid=1.0, kind='int', cc=23, fine=False, instant=True,
         steps=None, unit='ms_int', comment=None, range='12 to 48 ms, 1 ms steps (default 23)'),
    dict(port=12, sym='glide_up', name='Glide Up', short='Glide Up', label='Glide Up', group='glide',
         lo=0, hi=1, default=0, grid=0.0, kind='momentary', cc=24, fine=False, instant=True,
         steps=None, unit=None, comment=None, range='footswitch'),
    dict(port=13, sym='glide_down', name='Glide Down', short='Glide Down', label='Glide Down', group='glide',
         lo=0, hi=1, default=0, grid=0.0, kind='momentary', cc=25, fine=False, instant=True,
         steps=None, unit=None, comment=None, range='footswitch'),
    # Ports 14..19 (Remote, MIDI, Out R, readouts) are written by hand in the TTL
    dict(port=20, sym='classic', name='Classic Engine', short='Classic', label='Classic', group='settings',
         lo=0, hi=1, default=0, grid=0.0, kind='toggle', cc=27, fine=False, instant=True,
         steps=None, unit=None, range='toggle (header)',
         comment='Off: the new engine. On: the engine of versions up to 4.6, which uses Buffer.'),
]
