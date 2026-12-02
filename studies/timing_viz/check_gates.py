import argparse
import json
import math
import subprocess
import tempfile
import xml.etree.ElementTree as ET
from html.parser import HTMLParser
from pathlib import Path


HERE = Path(__file__).resolve().parent
HTML = HERE / 'timing_viz.html'
PERIOD = 3
STEP = 0.5
DELAYS = [tick * STEP for tick in range(21)]
EXPECTED = {
    'lumped': ([0, 0], [0, 0, 0], [0, 1, 2], False),
    'staggered': ([0, 1.5], [0, 1, 2], [0, 1, 2], True),
    'wheel-first': ([0, 0], [0, 0, 0], [2, 0, 1], True),
}
class Page(HTMLParser):
    def __init__(self, source):
        super().__init__()
        self.data = {}
        self.script = ''
        self.active = None
        self.feed(source)

    def handle_starttag(self, tag, attributes):
        attrs = dict(attributes)
        assert not {'src', 'href', 'srcset', 'action', 'poster'} & attrs.keys(), (tag, attrs)
        if tag == 'script':
            self.active = attrs['id'] if attrs.get('type') == 'application/json' else 'script'

    def handle_endtag(self, tag):
        if tag == 'script':
            self.active = None

    def handle_data(self, text):
        if self.active == 'script':
            self.script += text
        elif self.active:
            self.data[self.active] = json.loads(text)


def commands(spec, ticks, delay):
    return [(side, motor, issued, issued + spec['slots'][motor], issued + spec['slots'][motor] + delay)
            for tick in ticks for side, phase in enumerate(spec['phases'])
            for issued in [tick * PERIOD + phase] for motor in spec['order']]


def age_oracle(events, time):
    latest = {}
    for side, motor, issued, _, arrives in events:
        if arrives <= time:
            latest[side, motor] = issued
    return [[time - latest[side, motor] if (side, motor) in latest else None
             for motor in range(3)] for side in range(2)]


def check_timing(config):
    assert (config['periodMs'], config['stepMs'], config['maxDelayMs'], config['t1RightPhaseMs']) == (3, 0.5, 10, 1.5)
    assert config['motorNames'] == ['Re', 'Fr', 'Wh']
    assert set(config['schedules']) == set(EXPECTED)
    frames = ages = 0
    for name, expected in EXPECTED.items():
        spec = config['schedules'][name]
        phases, slots, order, bus = expected
        assert [spec[key] for key in ('phases', 'slots', 'order', 'bus')] == list(expected)
        for delay in DELAYS:
            events = commands(spec, range(11), delay)
            for side, motor, issued, send, arrives in events:
                assert issued % PERIOD == phases[side]
                assert send - issued == slots[motor]
                assert arrives - issued == slots[motor] + delay
                frames += 1
            for tick in range(61):
                time = tick * STEP
                actual = age_oracle(events, time)
                for side in range(2):
                    for motor in range(3):
                        origin = phases[side] + slots[motor] + delay
                        wanted = None if time < origin else slots[motor] + delay + (time - origin) % PERIOD
                        assert actual[side][motor] == wanted, (name, delay, time, side, motor)
                        ages += 1
    return frames, ages


def browser_check(browser, source):
    with tempfile.TemporaryDirectory(dir=HERE) as folder:
        work = Path(folder)
        args = [browser, '--headless', '--disable-gpu', '--disable-background-networking',
                '--no-first-run', f'--user-data-dir={work / "profile"}']
        for width, height, label in [(1280, 800, 'desktop'), (375, 1050, 'mobile')]:
            probe = f'''
<script>
try {{
  const same = (actual, expected) => {{
    if (JSON.stringify(actual) !== JSON.stringify(expected)) throw Error(JSON.stringify([actual, expected]));
  }};
  const elapsed = byId('seek');
  same(document.documentElement.scrollWidth, innerWidth);
  if (innerWidth !== {width}) throw Error('incorrect viewport: ' + innerWidth);
  if (!byId('timeline').querySelector('circle')) throw Error('timeline not rendered');
  byId('step').click(); same(state.nowMs, timingOnlyStart + config.stepMs);
  byId('play').click(); same(byId('play-label').textContent, 'Pause');
  byId('play').click(); same(byId('play-label').textContent, 'Play');
  byId('delay').value = '5'; byId('delay').dispatchEvent(new Event('input'));
  same(state.delayMs, 5);
  const burst = document.querySelector('input[value=wheel-first]');
  burst.click(); same(state.schedule, 'wheel-first');
  elapsed.value = '3'; elapsed.dispatchEvent(new Event('input'));
  same(state.nowMs, 3);
  const lumped = document.querySelector('input[value=lumped]');
  lumped.click(); same(state.schedule, 'lumped');
  const real = document.querySelector('input[value=staggered]'); real.click();
  for (const schedule of Object.keys(config.schedules)) {{
    for (let delayMs = 0; delayMs <= 10; delayMs += 0.5) {{
      const spec = config.schedules[schedule];
      for (let nowMs = 0; nowMs <= 30; nowMs += 0.5) {{
        const result = step(config, {{schedule, delayMs, nowMs}}, 0, 30);
        const pending = [];
        for (let tick = 0; tick <= 30; tick += 3) {{
          spec.phases.forEach((phase, side) => {{
            const computeMs = tick + phase;
            if (computeMs > 30) return;
            spec.order.forEach(motor => {{
              const sendMs = computeMs + spec.slots[motor];
              pending.push({{side, computeMs, motor, sendMs, applyMs: sendMs + delayMs}});
            }});
          }});
        }}
        same(result.commands, pending);
        const held = [[null,null,null],[null,null,null]];
        for (const event of pending) if (event.applyMs <= nowMs) held[event.side][event.motor] = nowMs - event.computeMs;
        same(result.held, held);
      }}
    }}
  }}
  document.body.dataset.browserGate = 'pass';
}} catch (error) {{ document.body.dataset.browserGate = error.message; }}
</script>'''
            test_page = work / 'test.html'
            test_page.write_text(source.replace('</body>', probe + '</body>'), encoding='utf-8')
            viewport = [f'--window-size={width},{height}', '--force-device-scale-factor=1']
            if label == 'mobile':
                viewport.extend(['--ozone-override-screen-size=375,1050', '--hide-scrollbars'])
            checked = subprocess.run(args + viewport + ['--dump-dom', test_page.as_uri()],
                                     check=True, capture_output=True, text=True, timeout=45)
            assert '<body data-browser-gate="pass">' in checked.stdout, checked.stdout.split('<body', 1)[-1][:240]
            shot = HERE / f'shot_{label}.png'
            subprocess.run(args + viewport + [f'--screenshot={shot}', HTML.as_uri()],
                           check=True, capture_output=True, timeout=45)
            assert shot.read_bytes().startswith(b'\x89PNG\r\n\x1a\n')
    print('Browser gates: PASS; controls, live JS math, no horizontal overflow and both screenshots [COMPUTED]')


def demo_svg(config):
    delay, playhead = 4, 8.5
    x = lambda value: 150 + 65 * value
    parts = ['<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 860 335" role="img" aria-labelledby="title">',
             '<title id="title">Calculated command age for a staggered schedule</title>',
             '<rect width="860" height="335" fill="#fff"/>',
             '<g font-family="sans-serif" font-size="14" fill="#233142">',
             '<text x="22" y="30" font-size="20">Firmware timing | staggered schedule</text>',
             '<text x="22" y="53">Calculated example: 4 ms extra transport; held age at the playhead</text>']
    for tick in range(10):
        parts += [f'<path d="M{x(tick)} 70v205" stroke="#dde3e9"/>',
                  f'<text x="{x(tick)}" y="297" text-anchor="middle">{tick}</text>']
    parts.append('<text x="443" y="319" text-anchor="middle">Time (ms)</text>')
    parts.append(f'<path d="M{x(playhead)} 70v205" stroke="#233142" stroke-dasharray="4 3"/>')
    events = commands(config['schedules']['staggered'], range(4), delay)
    ages = age_oracle(events, playhead)
    for side, (side_name, color) in enumerate((('Left', '#17639a'), ('Right', '#a54d0c'))):
        for motor, name in enumerate(config['motorNames']):
            y = 92 + (side * 3 + motor) * 34
            age = ages[side][motor]
            parts += [f'<text x="22" y="{y + 5}">{side_name} {name}</text>',
                      f'<text x="752" y="{y + 5}">{age:g} ms</text>']
            for event_side, event_motor, issued, sent, arrived in events:
                if (event_side, event_motor) != (side, motor) or not playhead - age == issued:
                    continue
                parts += [f'<path d="M{x(issued)} {y}H{x(arrived)}" stroke="{color}" stroke-width="3"/>',
                          f'<circle cx="{x(issued)}" cy="{y}" r="4" fill="white" stroke="{color}"/>',
                          f'<rect x="{x(sent)-2}" y="{y-2}" width="4" height="4" fill="{color}"/>',
                          f'<circle cx="{x(arrived)}" cy="{y}" r="4" fill="{color}"/>']
    return '\n'.join([*parts, '</g></svg>']) + '\n'


def main():
    parser = argparse.ArgumentParser(description='Verify the offline command timeline.')
    parser.add_argument('--write-demo', action='store_true')
    parser.add_argument('--browser', help='Optional existing Chromium executable')
    args = parser.parse_args()
    source = HTML.read_text(encoding='utf-8')
    page = Page(source)
    assert set(page.data) == {'timing-data'}
    assert "default-src 'none'" in source and 'url(' not in source and '@import' not in source
    config = page.data['timing-data']
    frames, ages = check_timing(config)
    demo = HERE.parents[1] / 'docs/studies/figures/firmware-timing.svg'
    expected = demo_svg(config)
    if args.write_demo:
        demo.write_text(expected, encoding='utf-8')
    assert demo.read_text(encoding='utf-8') == expected
    figure = ET.fromstring(expected)
    assert len(figure.findall('.//{*}circle')) == 12
    print(f'PASS: {frames} frame/apply instants; {ages} held ages; offline assets and deterministic SVG [COMPUTED]')
    if args.browser:
        browser_check(args.browser, source)


if __name__ == '__main__':
    main()


