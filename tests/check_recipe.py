"""Static checks on ricochet3k.mk: every TTL parses, ports and presets agree, the URI never changes,
and the embedded manual decodes to a PDF. Usage: python3 tests/check_recipe.py [ricochet3k.mk]"""
import base64
import re
import sys
import rdflib
from rdflib.namespace import RDF

LV2 = rdflib.Namespace('http://lv2plug.in/ns/lv2core#')
PSET = rdflib.Namespace('http://lv2plug.in/ns/ext/presets#')
URI = rdflib.URIRef('urn:guky667:ricochet3k')  # published: must never change

mk = open(sys.argv[1] if len(sys.argv) > 1 else 'ricochet3k.mk').read()
blocks = dict(re.findall(r'^define (RICOCHET3K_\w+)\n(.*?)^endef', mk, re.S | re.M))
errors = []

graphs = {}
for name in ('MANIFEST_TTL', 'PLUGIN_TTL', 'PRESETS_TTL', 'MODGUI_TTL'):
    try:
        graphs[name] = rdflib.Graph().parse(data=blocks['RICOCHET3K_' + name], format='turtle')
    except Exception as e:  # noqa: BLE001
        errors.append(f'{name} does not parse: {e}')
if errors:
    print('\n'.join(errors)); sys.exit(1)

plugin = graphs['PLUGIN_TTL']
if (URI, RDF.type, LV2.Plugin) not in plugin:
    errors.append('plugin URI is not urn:guky667:ricochet3k')
minor, micro = plugin.value(URI, LV2.minorVersion), plugin.value(URI, LV2.microVersion)

ports = {}
for p in plugin.objects(URI, LV2.port):
    sym = str(plugin.value(p, LV2.symbol))
    rng = [plugin.value(p, k) for k in (LV2.minimum, LV2.maximum, LV2.default)]
    ports[sym] = (int(plugin.value(p, LV2['index'])), *[None if v is None else float(v) for v in rng])
idx = sorted(v[0] for v in ports.values())
if idx != list(range(len(idx))):
    errors.append(f'port indexes are not 0..{len(idx)-1}: {idx}')
for sym, (i, lo, hi, d) in ports.items():
    if lo is not None and d is not None and not lo <= d <= hi:
        errors.append(f'port {sym}: default {d} outside {lo}..{hi}')

presets = graphs['PRESETS_TTL']
n_presets = 0
for pr in presets.subjects(RDF.type, PSET.Preset):
    n_presets += 1
    label = presets.value(pr, rdflib.RDFS.label)
    for p in presets.objects(pr, LV2.port):
        sym, val = str(presets.value(p, LV2.symbol)), float(presets.value(p, PSET.value))
        if sym not in ports:
            errors.append(f'preset {label}: unknown port {sym}')
        elif ports[sym][1] is not None and not ports[sym][1] <= val <= ports[sym][2]:
            errors.append(f'preset {label}: {sym} = {val} outside {ports[sym][1]}..{ports[sym][2]}')

pdf = base64.b64decode(''.join(blocks['RICOCHET3K_MANUAL_B64'].split()))
if not pdf.startswith(b'%PDF'):
    errors.append('embedded manual is not a PDF')
if any(len(l) > 76 for l in blocks['RICOCHET3K_MANUAL_B64'].splitlines()):
    errors.append('manual base64 has lines over 76 characters')
if '$' in blocks['RICOCHET3K_CPP'].replace('$$', ''):
    errors.append('a single $ in the C++ block would be eaten by make')

print(f'version {minor}.{micro}, {len(ports)} ports, {n_presets} presets, manual {len(pdf)//1024} KB')
print('\n'.join(errors) if errors else 'PASS')
sys.exit(1 if errors else 0)
