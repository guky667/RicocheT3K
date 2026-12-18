"""Assembles lab/ricochet3klab.mk: "RicocheT3K Lab", an experimental build that installs next to RicocheT3K.

Same engine (src/engine.cpp) under its own URI, plus four ports for the experiments:
  18 tracked   Search: Full / Tracked (only splice jumps near whole periods of the played note)
  22 splice    Smart (search + matched crossfade) / Blind (fixed jump + crossfade) / Raw (fixed jump, hard cut)
  23, 24       outputs: splices per second, their average match (NCC, %) over ~0.5 s
  19 autobuf   Buffer: Manual / Auto (2 ms + two periods + 3 ms, never above the Buffer knob)
  20 note_hz   output: the tracked pitch in Hz (0 = none)
  21 buf_now   output: the Buffer in use, ms
Both switches off = the same sound as RicocheT3K. Own face (src/lab/modgui, green/violet), no presets or manual.
Usage: python3 tools/build_lab.py   (writes lab/ricochet3klab.mk and lab/ricochet3klab.ttl)
Face: python3 tools/lab_knob.py (knob sprite), python3 tools/render_face.py --lab --update (screenshots)
"""
import base64
import pathlib
import sys

ROOT = pathlib.Path(__file__).resolve().parent.parent
URI, LAB = 'urn:guky667:ricochet3k', 'urn:guky667:ricochet3k-lab'

cpp = (ROOT / 'src/engine.cpp').read_text().rstrip('\n')
cpp = cpp.replace(f'kUri = "{URI}"', f'kUri = "{LAB}"', 1)
if LAB not in cpp or '$' in cpp.replace('$$', ''):
    sys.exit('engine.cpp: URI not found, or a single $ (make would eat it)')

ttl = (ROOT / 'src/lv2/ricochet3k.ttl').read_text().rstrip('\n')
ttl = ttl.replace(f'<{URI}>', f'<{LAB}>').replace(f'<{URI}#', f'<{LAB}#')
ttl = ttl.replace('doap:name "RicocheT3K"', 'doap:name "RicocheT3K Lab"').replace('mod:label "RicocheT3K"', 'mod:label "R3K Lab"')
extra = ''' , [
    a lv2:InputPort , lv2:ControlPort ; lv2:index 18 ; lv2:symbol "tracked" ; lv2:name "Tracked search" ;
    lv2:portProperty lv2:integer , lv2:toggled ; lv2:default 0 ; lv2:minimum 0 ; lv2:maximum 1
  ] , [
    a lv2:InputPort , lv2:ControlPort ; lv2:index 19 ; lv2:symbol "autobuf" ; lv2:name "Auto buffer" ;
    lv2:portProperty lv2:integer , lv2:toggled ; lv2:default 0 ; lv2:minimum 0 ; lv2:maximum 1
  ] , [
    a lv2:OutputPort , lv2:ControlPort ; lv2:index 20 ; lv2:symbol "note_hz" ; lv2:name "Tracked note" ;
    lv2:default 0 ; lv2:minimum 0 ; lv2:maximum 1500 ;
    units:unit [ a units:Unit ; rdfs:label "hertz" ; units:symbol "Hz" ; units:render "%.0f Hz" ]
  ] , [
    a lv2:OutputPort , lv2:ControlPort ; lv2:index 21 ; lv2:symbol "buf_now" ; lv2:name "Buffer now" ;
    lv2:default 23 ; lv2:minimum 12 ; lv2:maximum 48 ;
    units:unit [ a units:Unit ; rdfs:label "milliseconds" ; units:symbol "ms" ; units:render "%.0f ms" ]
  ] , [
    a lv2:InputPort , lv2:ControlPort ; lv2:index 22 ; lv2:symbol "splice" ; lv2:name "Splices" ;
    lv2:portProperty lv2:integer , lv2:enumeration ; lv2:default 0 ; lv2:minimum 0 ; lv2:maximum 2 ;
    lv2:scalePoint [ rdfs:label "Smart" ; rdf:value 0 ] ;
    lv2:scalePoint [ rdfs:label "Blind" ; rdf:value 1 ] ;
    lv2:scalePoint [ rdfs:label "Raw" ; rdf:value 2 ]
  ] , [
    a lv2:OutputPort , lv2:ControlPort ; lv2:index 23 ; lv2:symbol "splice_rate" ; lv2:name "Splices per second" ;
    lv2:default 0 ; lv2:minimum 0 ; lv2:maximum 500
  ] , [
    a lv2:OutputPort , lv2:ControlPort ; lv2:index 24 ; lv2:symbol "match" ; lv2:name "Splice match" ;
    lv2:default 0 ; lv2:minimum 0 ; lv2:maximum 100 ; units:unit units:pc
  ] .'''
end = ttl.index('lv2:name "Out R (Pitch 2)"\n  ] .') + len('lv2:name "Out R (Pitch 2)"\n  ]')
ttl = ttl[:end] + extra + ttl[end + 2:]

gui = ROOT / 'src' / 'lab' / 'modgui'
modgui = (ROOT / 'src/lv2/modgui.ttl').read_text().rstrip('\n').replace(f'<{URI}>', f'<{LAB}>')
modgui = modgui.replace('ricochet3k', 'ricochet3klab').replace('ricochet3klab-lab', 'ricochet3k-lab')
modgui = '\n'.join(l for l in modgui.splitlines() if 'modgui:documentation' not in l)
modgui = modgui.replace('modgui:label "RicocheT3K" ;', 'modgui:label "R3K Lab" ;\n    modgui:monitoredOutputs [ lv2:symbol "note_hz" ] , [ lv2:symbol "buf_now" ] , [ lv2:symbol "splice_rate" ] , [ lv2:symbol "match" ] ;')
if 'monitoredOutputs' not in modgui:
    sys.exit('modgui.ttl: label line not found')


def text(name):
    t = (gui / name).read_text().rstrip('\n')
    if '$' in t.replace('$$', ''):
        sys.exit(f'{name}: a single $ would be eaten by make')
    return t


def b64(name):
    return base64.encodebytes((gui / name).read_bytes()).decode().rstrip('\n')


manifest = f'''@prefix lv2: <http://lv2plug.in/ns/lv2core#> .
@prefix rdfs: <http://www.w3.org/2000/01/rdf-schema#> .
<{LAB}>
  a lv2:Plugin , lv2:PitchPlugin ;
  lv2:binary <ricochet3klab.so> ;
  rdfs:seeAlso <ricochet3klab.ttl> , <modgui.ttl> .'''

mk = f'''# Copyright (c) 2026 guky667, Gemini & Claude
# Pitch-shifter engine ported from the TONE3000 plugin (https://github.com/tone-3000/tone3000-plugin):
# Copyright (c) 2026 TONE3000. Used under the MIT License.
# SPDX-License-Identifier: MIT
# RICOCHET3K LAB -- experimental RicocheT3K (tracked search, auto buffer). GENERATED by tools/build_lab.py.

RICOCHET3KLAB_VERSION = 61d38eb638449647fb8395a35c5b8dab7e981ba7
RICOCHET3KLAB_SITE = https://github.com/DISTRHO/DPF.git
RICOCHET3KLAB_SITE_METHOD = git
RICOCHET3KLAB_BUNDLES = ricochet3klab.lv2

define RICOCHET3KLAB_CPP
{cpp}
endef

define RICOCHET3KLAB_MANIFEST_TTL
{manifest}
endef

define RICOCHET3KLAB_PLUGIN_TTL
{ttl}
endef

define RICOCHET3KLAB_MODGUI_TTL
{modgui}
endef

define RICOCHET3KLAB_MODGUI_HTML
{text('icon-ricochet3klab.html')}
endef

define RICOCHET3KLAB_MODGUI_CSS
{text('stylesheet-ricochet3klab.css')}
endef

define RICOCHET3KLAB_MODGUI_JS
{text('script-ricochet3klab.js')}
endef

define RICOCHET3KLAB_SCREENSHOT_B64
{b64('screenshot-ricochet3klab.png')}
endef

define RICOCHET3KLAB_THUMBNAIL_B64
{b64('thumbnail-ricochet3klab.png')}
endef

define RICOCHET3KLAB_KNOB_B64
{b64('ricochet3klab-knob.png')}
endef

define RICOCHET3KLAB_FS_B64
{b64('ricochet3klab-fs.png')}
endef

export RICOCHET3KLAB_CPP

define RICOCHET3KLAB_CONFIGURE_CMDS
	mkdir -p $(@D)/ricochet3klab
	printf '%s\\n' "$$RICOCHET3KLAB_CPP" > $(@D)/ricochet3klab/Ricochet3kLab.cpp
endef

define RICOCHET3KLAB_BUILD_CMDS
	$(TARGET_CXX) $(TARGET_CXXFLAGS) -O3 -fno-math-errno -fno-trapping-math -std=c++14 -fPIC -shared -fvisibility=hidden \\
		-I$(@D)/distrho/src/lv2 $(@D)/ricochet3klab/Ricochet3kLab.cpp \\
		-o $(@D)/ricochet3klab/ricochet3klab.so $(TARGET_LDFLAGS) -lm
endef

define RICOCHET3KLAB_INSTALL_TARGET_CMDS
	mkdir -p $($(PKG)_PKGDIR)/ricochet3klab.lv2/modgui
	cp $(@D)/ricochet3klab/ricochet3klab.so $($(PKG)_PKGDIR)/ricochet3klab.lv2/
	$(file >$(@D)/.m.ttl,$(RICOCHET3KLAB_MANIFEST_TTL))
	cp $(@D)/.m.ttl $($(PKG)_PKGDIR)/ricochet3klab.lv2/manifest.ttl
	$(file >$(@D)/.p.ttl,$(RICOCHET3KLAB_PLUGIN_TTL))
	cp $(@D)/.p.ttl $($(PKG)_PKGDIR)/ricochet3klab.lv2/ricochet3klab.ttl
	$(file >$(@D)/.g.ttl,$(RICOCHET3KLAB_MODGUI_TTL))
	cp $(@D)/.g.ttl $($(PKG)_PKGDIR)/ricochet3klab.lv2/modgui.ttl
	$(file >$(@D)/.g.html,$(RICOCHET3KLAB_MODGUI_HTML))
	cp $(@D)/.g.html $($(PKG)_PKGDIR)/ricochet3klab.lv2/modgui/icon-ricochet3klab.html
	$(file >$(@D)/.g.css,$(RICOCHET3KLAB_MODGUI_CSS))
	cp $(@D)/.g.css $($(PKG)_PKGDIR)/ricochet3klab.lv2/modgui/stylesheet-ricochet3klab.css
	$(file >$(@D)/.g.js,$(RICOCHET3KLAB_MODGUI_JS))
	cp $(@D)/.g.js $($(PKG)_PKGDIR)/ricochet3klab.lv2/modgui/script-ricochet3klab.js
	$(file >$(@D)/.s.b64,$(RICOCHET3KLAB_SCREENSHOT_B64))
	base64 -d $(@D)/.s.b64 > $($(PKG)_PKGDIR)/ricochet3klab.lv2/modgui/screenshot-ricochet3klab.png
	$(file >$(@D)/.t.b64,$(RICOCHET3KLAB_THUMBNAIL_B64))
	base64 -d $(@D)/.t.b64 > $($(PKG)_PKGDIR)/ricochet3klab.lv2/modgui/thumbnail-ricochet3klab.png
	$(file >$(@D)/.k.b64,$(RICOCHET3KLAB_KNOB_B64))
	base64 -d $(@D)/.k.b64 > $($(PKG)_PKGDIR)/ricochet3klab.lv2/modgui/ricochet3klab-knob.png
	$(file >$(@D)/.f.b64,$(RICOCHET3KLAB_FS_B64))
	base64 -d $(@D)/.f.b64 > $($(PKG)_PKGDIR)/ricochet3klab.lv2/modgui/ricochet3klab-fs.png
endef

$(eval $(generic-package))
'''
(ROOT / 'lab').mkdir(exist_ok=True)
(ROOT / 'lab' / 'ricochet3klab.ttl').write_text(ttl + '\n')
out = ROOT / 'lab' / 'ricochet3klab.mk'
out.write_text(mk)
print(f'wrote {out.relative_to(ROOT)} ({len(mk) // 1024} KB)')
