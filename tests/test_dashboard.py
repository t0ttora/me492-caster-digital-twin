import csv
import json
import math
from zipfile import ZipFile
import re
import subprocess
import unittest
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'scripts'))
import build_site

class DashboardTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        result = subprocess.run(['python3', 'scripts/build_site.py', '--issues-file', 'site/issue-snapshot.json'], cwd=ROOT, capture_output=True, text=True)
        if result.returncode:
            raise AssertionError('Build failed: ' + result.stderr)
        cls.pages = {slug: (ROOT / '_site' / f'{slug}.html').read_text() for slug, _ in build_site.PAGES}
        cls.html = ''.join(cls.pages.values())
        cls.data = json.loads((ROOT / '_site/project.json').read_text())

    def test_source_grounded_scope(self):
        self.assertEqual(len(self.data['weeks']), 16)
        self.assertEqual(sum(w['hours'] for w in self.data['weeks']), 252)
        self.assertEqual(len(self.data['gates']), 6)
        with (ROOT / 'docs/research/run-inventory.csv').open() as source:
            self.assertEqual(self.data['published_runs'], len(list(csv.DictReader(source))))
        for phrase in ['Oluş Emre Demir', 'Independent pose reference', 'D01']:
            self.assertIn(phrase, self.html)

    def test_real_content_without_javascript(self):
        self.assertEqual(self.html.count('class="task"'), 22)
        self.assertEqual(self.html.count('data-kind="gate"'), 6)
        for phrase in ['Scope and preparation', 'Completed work', 'Published reports', 'Oluş Emre Demir']:
            self.assertIn(phrase, self.html)

    def test_links_and_public_artifact(self):
        build_site.validate_links()
        files = [p for p in (ROOT / '_site').rglob('*') if p.is_file()]
        self.assertEqual(
            {path.stem for path in (ROOT / '_site/reports').glob('*.pdf')},
            {name for name, _ in build_site.REPORTS},
        )
        self.assertFalse(any('.git' in p.parts or p.suffix in {'.py', '.md', '.env'} for p in files))
        self.assertTrue((ROOT / '_site/.nojekyll').exists())

    def test_task_reading_and_report_links(self):
        page = self.pages['tasks']
        self.assertIn('<dialog id="task-inspector"', page)
        self.assertIn('data-kind-filter="weekly"', page)
        self.assertIn('10 person-hours planned', page)
        self.assertIn('Planned decision date 2026-10-16', page)
        url = build_site.GH + '/blob/main/reports/ME492_Timetable_EN.pdf'
        self.assertEqual(build_site.safe_link(url), 'report-ME492_Timetable_EN.html')

    def test_overview_checkpoint_and_results_qualification(self):
        matrix = json.loads((ROOT / 'reports/janus/qualification-matrix.json').read_text())
        passed = sum(case['status'] == 'passed' for case in matrix['cases'])
        results = self.pages['results']
        self.assertIn(f'<strong>{passed} of {len(matrix["cases"])}</strong> cases passed', results)
        self.assertIn('All 72 environment checks passed.', results)
        for track, result in [('Python V2.3', '29 / 29'), ('Native Simscape', '16 / 16'), ('ROS 2 / Gazebo', '27 / 27')]:
            self.assertIn(f'>{track}</a></dt><dd>{result}</dd>', results)
        overview = self.pages['index']
        self.assertIn('Calibrated model, first predictor', overview)
        self.assertIn('id="current-work-title"', overview)
        self.assertIn('href="prediction.html"', overview)
        self.assertIn('nothing has run on the robot yet', overview)
        self.assertIn('id="research-status"', overview)
        self.assertNotIn('environment checks', overview)
        for technical_page in ('python', 'simscape', 'ros-gazebo'):
            self.assertIn(f'href="{technical_page}.html"', overview)
        self.assertNotIn('<iframe', self.pages['index'])
        self.assertIn(f'lists {self.data["published_runs"]} physical runs', results)
        self.assertEqual(self.pages['progress'].count('class="status-chart"'), 2)

    def test_results_index_and_live_trace_downloads(self):
        page = self.pages['results']
        matrix = json.loads((ROOT / 'reports/janus/qualification-matrix.json').read_text())
        self.assertEqual(page.count('class="case-entry"'), len(matrix['cases']))
        for case in matrix['cases']:
            self.assertEqual(page.count(f'id="case-{case["case_id"]}"'), 1)
        for case in ('M02', 'Q08', 'O05'):
            directory = ROOT / 'reports/janus/ros2/live'
            self.assertEqual(json.loads((directory / f'{case}-acceptance.json').read_text())['status'], 'passed')
            with (directory / f'{case}-telemetry.csv').open() as source:
                self.assertTrue({'truth', 'request', 'guard_output'} <= {row['source'] for row in csv.DictReader(source)})
            for file in (f'{case}-telemetry.csv', f'{case}-acceptance.json'):
                self.assertIn(f'href="reports/janus/ros2/live/{file}"', page)

    def test_each_case_has_a_replay_and_video(self):
        output = ROOT / '_site/scenes'
        index = json.loads((output / 'data/index.json').read_text())['cases']
        caster = [case for case in index if case['id'].startswith('C')]
        index = [case for case in index if case not in caster]
        self.assertEqual([case['id'] for case in caster], ['C01', 'C02', 'C03'])
        for case in caster:
            tracks = json.loads((output / f"data/{case['id']}.json").read_text())['tracks']
            self.assertEqual(len(tracks), case['variants'])
            for track in tracks:
                self.assertEqual(track['setup']['layout'], 'front')
                self.assertIn('Not checked against a measured caster angle', track['setup']['fixtureNote'])
        self.assertEqual(len(index), 40)
        self.assertEqual(sum(case['variants'] for case in index), 59)
        page = self.pages['results']
        notes = json.loads((ROOT / 'site/case-notes.json').read_text())
        for case in index:
            code = case['id']
            self.assertEqual([case['titleEn'], case['noteEn']], notes[code])
            entry = page.split(f'id="case-{code}"', 1)[1].split('</details>', 1)[0]
            self.assertIn(f'href="scenes/?vaka={code}"', entry)
            tracks = json.loads((output / f'data/{code}.json').read_text())['tracks']
            self.assertEqual(len(tracks), case['variants'])
            video = tracks[0]['media'] or f'clips/{code}.mp4'
            self.assertIn(f'data-case-video="scenes/{video}"', entry)
            self.assertIn(f'href="scenes/{video}"', entry)
            with (output / video).open('rb') as clip:
                self.assertEqual(clip.read(8)[4:8], b'ftyp')
            for track in tracks:
                self.assertNotIn('source', track)
                setup = track['setup']
                self.assertNotIn('fixtureFile', setup)
                if track['media']:
                    self.assertEqual(setup['markers'], [], 'Recorded RGB input has no in-world placard')
                if code == 'Q07':
                    self.assertEqual(setup['markerTimeline'], [[.866, None], [1.676, .12]])
                if code == 'Q06':
                    self.assertNotIn('markerTimeline', setup)
                for a, b in zip(track['samples'], track['samples'][1:]):
                    self.assertLess(a[0], b[0], code)
                    self.assertLess(math.dist(a[1:3], b[1:3]) / (b[0] - a[0]), .5, code)
        self.assertTrue((output / 'assets/caster-kit.glb').exists())

    def test_weekly_and_gate_views_share_task_status_and_evidence(self):
        fixture = build_site.neutral_name(json.loads((ROOT / 'site/issue-snapshot.json').read_text())['issues'])
        by_number = {issue['number']: issue for issue in fixture}
        for slug, numbers in [('roadmap', range(1, 17)), ('progress', range(1, 17)), ('decisions', range(17, 23))]:
            page = self.pages[slug]
            self.assertEqual(page.count('data-progress-issue='), len(numbers))
            for number in numbers:
                issue = by_number[number]
                row = page.split(f'data-progress-issue="{number}"', 1)[1].split('</tr>', 1)[0]
                self.assertIn(build_site.badge(build_site.state(issue)), row)
                self.assertIn(f'href="tasks.html#task-{number}"', row)
                review = build_site.evidence_review(issue)
                self.assertTrue(review)
                self.assertIn(review, row)
        roadmap = self.pages['roadmap']
        for number in (1, 5, 9, 13):
            self.assertIn(f'href="#week-W{number:02d}"', roadmap)
        for number in range(1, 17):
            self.assertIn(f'id="week-W{number:02d}"', roadmap)
        self.assertEqual(roadmap.count('class="gantt-bar"'), 4)

    def test_embedded_report_readers(self):
        for name, title in build_site.REPORTS:
            page = (ROOT / '_site' / f'report-{name}.html').read_text()
            self.assertIn(f'data-pdf="reports/{name}.pdf"', page)
            self.assertIn('assets/pdf-reader.mjs', page)
            self.assertIn('id="pdf-page"', page)
            self.assertIn('Download PDF', page)
            self.assertIn(f'href="report-{name}.html"', self.pages['library'])
        self.assertTrue((ROOT / '_site/assets/pdfjs/pdf.worker.min.mjs').exists())

    def test_public_pages_use_the_neutral_project_name(self):
        for path in (ROOT / '_site').rglob('*.html'):
            self.assertNotRegex(path.read_text(), r'\bJANUS\b', path.name)
        self.assertEqual(build_site.neutral_name([{'body': 'a\nJANUS run'}]), [{'body': 'a\nCaster twin run'}])

    def test_accessibility_basics(self):
        for page in self.pages.values():
            self.assertIn('lang="en"', page)
            interface = re.sub(r'<(?:p|dd) lang="tr">.*?</(?:p|dd)>', '', page)
            for phrase in ['Görev', 'İlerleme', 'Kütüphane', 'koşulları', 'Yol haritası']:
                self.assertNotIn(phrase, interface)
        self.assertIn('Skip to content', self.html)
        for slug, page in self.pages.items():
            self.assertEqual(page.count('<h1'), 1, slug)
        self.assertIn('aria-live="polite"', self.html)
        self.assertIn('aria-label="Arche home"', self.html)

    def test_interface_ids_used_by_the_script_exist(self):
        script = (ROOT / 'site/app.js').read_text()
        self.assertIn('figureViewer.showModal()', script)
        for name in set(re.findall(r"querySelector\('#((?:figure|library|task)-[a-z-]+)'\)", script)):
            self.assertIn(f'id="{name}"', self.html, name)

    def test_separate_routes_without_invented_visuals(self):
        self.assertEqual(len(self.pages), 13)
        for slug, page in self.pages.items():
            if slug in ('python', 'simscape', 'ros-gazebo'):
                self.assertIn('data-page="index" aria-current="location"', page)
            else:
                self.assertIn(f'data-page="{slug}" aria-current="page"', page)
            self.assertNotIn('data-page="manifesto"', page)
            self.assertNotIn('<svg', re.search(r'<main.*?</main>', page, re.S)[0])  # Interface icons live outside the content.
            self.assertNotIn('experiment-figure', page)
            self.assertIn('href="tasks.html"', page)
        self.assertNotIn('class="task"', self.pages['index'])
        self.assertIn('class="task"', self.pages['tasks'])
        self.assertIn('Semester Gantt timetable', self.pages['roadmap'])
        self.assertIn('journal-entry', self.pages['progress'])

    def test_downloads_ship_the_public_model_sources(self):
        downloads = ROOT / '_site/downloads'
        with ZipFile(downloads / 'arche-python-lab.zip') as archive:
            self.assertEqual(archive.read('arche-tui/backend.py'), (ROOT / 'arche-tui/backend.py').read_bytes())
            self.assertIn('caster-physics-python-v2/twin.py', archive.namelist())
            examples = archive.read('scripts/browser_examples.py').decode()
            for name in ('torque_baseline', 'compare_s_turn'):
                self.assertIn(f'def {name}():', examples)
                self.assertIn(f'def {name}():', self.pages['python'])
                self.assertIn(f'data-python-example="{name}"', self.pages['python'])
        lab = (ROOT / '_site/scenes/index.html').read_text()
        self.assertLess(lab.index('class="header"'), lab.index('class="lab-heading"'))
        self.assertIn('data-page="scenes" aria-current="page"', lab)
        with ZipFile(downloads / 'arche-ros2.zip') as archive:
            self.assertEqual(archive.read('janus/ros2/src/arche_sim/worlds/janus.sdf'), (downloads / 'janus.sdf').read_bytes())
        simscape = ROOT / 'models/simscape-v6/caster_visual_v6_measurements.slx'
        self.assertEqual((downloads / simscape.name).read_bytes(), simscape.read_bytes())

    def test_untrusted_text_and_evidence_status(self):
        build_site.check()
        self.assertEqual(build_site.state({'state':'open','labels':[{'name':'status:planned'},{'name':'status:blocked'}]}), 'conflicting')
        self.assertIn('&lt;img', build_site.markdown('<img src=x onerror=alert(1)>'))
        self.assertEqual(build_site.safe_link('javascript:alert(1)'), '#')

if __name__ == '__main__':
    unittest.main()
