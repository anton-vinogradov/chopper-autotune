import importlib
import importlib.util
from pathlib import Path
import re
import subprocess

import pytest

import chopper_autotune

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('release', ROOT / 'scripts/release.py')
release = importlib.util.module_from_spec(spec)
spec.loader.exec_module(release)


def git(repo: Path, *args: str) -> str:
    return subprocess.check_output(['git', '-C', str(repo), *args], text=True).strip()


@pytest.fixture
def release_repo(tmp_path: Path) -> Path:
    repo = tmp_path / 'repo'
    repo.mkdir()
    git(repo, 'init', '-q', '-b', 'main')
    git(repo, 'config', 'user.email', 'test@example.com')
    git(repo, 'config', 'user.name', 'Test')
    (repo / 'README.md').write_text('chopper\n', encoding='utf-8')
    git(repo, 'add', 'README.md')
    git(repo, 'commit', '-q', '-m', 'initial')
    git(repo, 'update-ref', 'refs/remotes/origin/main', 'HEAD')
    return repo


def test_pyproject_declares_single_source_dynamic_version(tmp_path):
    assert re.fullmatch(r'[0-9]{1,4}(?:\.[0-9]{1,3}){2}', chopper_autotune.__version__)
    pyproject = (ROOT / 'pyproject.toml').read_text(encoding='utf-8')
    assert 'dynamic = ["version"]' in pyproject
    assert not re.search(r'^version\s*=\s*"', pyproject, re.M)
    match = re.search(r'^version\s*=\s*\{\s*attr\s*=\s*"([^"]+)"\s*\}', pyproject, re.M)
    assert match is not None
    module_name, _, attr_name = match.group(1).rpartition('.')
    assert getattr(importlib.import_module(module_name), attr_name) == chopper_autotune.__version__
    try:
        build_meta = importlib.import_module('setuptools.build_meta')
    except ModuleNotFoundError:
        return
    dist_info = build_meta.prepare_metadata_for_build_wheel(str(tmp_path))
    meta_text = (tmp_path / dist_info / 'METADATA').read_text(encoding='utf-8')
    assert f'Version: {chopper_autotune.__version__}' in meta_text


def test_package_version_is_never_older_than_existing_release_tags():
    if not (ROOT / '.git').exists():
        return
    tags = release.release_tags(ROOT)
    if tags:
        assert release.parse_version(chopper_autotune.__version__) >= release.parse_version(tags[-1][1:])


def test_agents_rules_links_resolve():
    agents = ROOT / 'AGENTS.md'
    text = agents.read_text(encoding='utf-8')
    links = [link for link in re.findall(r'\]\(([^ )]+)', text) if ':' not in link]
    assert links
    for link in links:
        path, _, _ = link.partition('#')
        if path:
            assert (ROOT / path).is_file(), link


def test_check_tag_extracts_title_and_markdown_headings_from_annotated_tag(release_repo, tmp_path):
    tag = 'v' + chopper_autotune.__version__
    notes_in = tmp_path / 'tag_message.md'
    notes_in.write_text(
        f'{tag} — Milestone release\n\n## New features\n\n- Verified multi-speed check\n',
        encoding='utf-8',
    )
    git(release_repo, 'tag', '-a', '--cleanup=verbatim', tag, '-F', str(notes_in))
    title_out = tmp_path / 'title.txt'
    notes_out = tmp_path / 'notes.md'
    gh_out = tmp_path / 'github_output.txt'
    assert release.main([
        tag, '--repo', str(release_repo),
        '--github-output', str(gh_out),
        '--title-out', str(title_out),
        '--notes-out', str(notes_out),
    ]) == 0
    assert title_out.read_text(encoding='utf-8').strip() == f'{tag} — Milestone release'
    assert notes_out.read_text(encoding='utf-8').strip() == (
        '## New features\n\n- Verified multi-speed check'
    )
    assert f'should_release=true\ntag={tag}\ntarget=\n' == gh_out.read_text(encoding='utf-8')


def test_check_tag_leaves_notes_empty_for_lightweight_tag(release_repo):
    tag = 'v' + chopper_autotune.__version__
    git(release_repo, 'tag', tag)
    assert release.check_tag(release_repo, tag) == (tag, None)


def test_check_tag_rejects_tag_mismatching_package_version(release_repo):
    git(release_repo, 'tag', 'v9.9.9')
    with pytest.raises(ValueError, match=re.escape(chopper_autotune.__version__)):
        release.check_tag(release_repo, 'v9.9.9')


def test_check_tag_rejects_stale_installed_metadata_when_requested(release_repo):
    tag = 'v' + chopper_autotune.__version__
    git(release_repo, 'tag', tag)
    with pytest.raises(ValueError, match='Package metadata'):
        release.check_tag(release_repo, tag, verify_installed=True, installed_version='0.0.1')


def test_check_tag_rejects_commit_outside_main_branch(release_repo):
    tag = 'v' + chopper_autotune.__version__
    git(release_repo, 'checkout', '-q', '-b', 'side')
    (release_repo / 'side.txt').write_text('unmerged\n', encoding='utf-8')
    git(release_repo, 'add', 'side.txt')
    git(release_repo, 'commit', '-q', '-m', 'side commit')
    git(release_repo, 'tag', tag)
    with pytest.raises(ValueError, match='not on refs/remotes/origin/main'):
        release.check_tag(release_repo, tag)


def test_from_main_skips_when_current_version_tag_already_exists(release_repo, tmp_path):
    tag = 'v' + chopper_autotune.__version__
    git(release_repo, 'tag', tag)
    (release_repo / 'README.md').write_text('docs tweak\n', encoding='utf-8')
    git(release_repo, 'commit', '-q', '-am', 'docs')
    git(release_repo, 'update-ref', 'refs/remotes/origin/main', 'HEAD')
    head = git(release_repo, 'rev-parse', 'HEAD')
    gh_out = tmp_path / 'github_output.txt'
    assert release.main([
        '--from-main', head, '--repo', str(release_repo), '--github-output', str(gh_out),
    ]) == 0
    assert gh_out.read_text(encoding='utf-8') == 'should_release=false\ntag=\ntarget=\n'


def test_from_main_plans_release_when_version_exceeds_existing_tags(release_repo, tmp_path, monkeypatch):
    git(release_repo, 'tag', 'v1.0.0')
    (release_repo / 'README.md').write_text('milestone\n', encoding='utf-8')
    git(release_repo, 'commit', '-q', '-am', 'bump to 1.1.0')
    git(release_repo, 'update-ref', 'refs/remotes/origin/main', 'HEAD')
    head = git(release_repo, 'rev-parse', 'HEAD')
    monkeypatch.setattr(chopper_autotune, '__version__', '1.1.0')
    gh_out = tmp_path / 'github_output.txt'
    title_out = tmp_path / 'title.txt'
    assert release.main([
        '--from-main', head, '--repo', str(release_repo),
        '--github-output', str(gh_out), '--title-out', str(title_out),
    ]) == 0
    assert title_out.read_text(encoding='utf-8').strip() == 'v1.1.0'
    assert gh_out.read_text(encoding='utf-8') == f'should_release=true\ntag=v1.1.0\ntarget={head}\n'


def test_from_main_rejects_version_downgrade_below_latest_tag(release_repo):
    git(release_repo, 'tag', 'v1.0.0')
    head = git(release_repo, 'rev-parse', 'HEAD')
    with pytest.raises(ValueError, match='older than latest release tag v1.0.0'):
        release.plan_main_release(release_repo, head, source_version='0.9.9')
