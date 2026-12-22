"""Verify or plan a release from package version, Git tags, and main branch history."""
from __future__ import annotations

import argparse
from importlib import metadata
from pathlib import Path
import re
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
VERSION_RE = re.compile(r'^[0-9]+\.[0-9]+\.[0-9]+$')
sys.path.insert(0, str(ROOT))
try:
    import chopper_autotune
finally:
    sys.path.pop(0)


def git(repo: Path, *args: str) -> str:
    return subprocess.check_output(['git', '--no-optional-locks', '-C', str(repo), *args],
                                   text=True).strip()


def parse_version(version: str) -> 'tuple[int, int, int]':
    if not VERSION_RE.fullmatch(version):
        raise ValueError('Expected a three-part version X.Y.Z, got %s.' % version)
    major, minor, patch = (int(part) for part in version.split('.'))
    return major, minor, patch


def release_tags(repo: Path) -> 'list[str]':
    names = git(repo, 'tag', '-l', 'v[0-9]*.[0-9]*.[0-9]*').splitlines()
    tags = [name for name in names if VERSION_RE.fullmatch(name[1:])]
    return sorted(tags, key=lambda name: parse_version(name[1:]))


def check_ancestor(repo: Path, commit: str, main_ref: str) -> None:
    if subprocess.run(['git', '--no-optional-locks', '-C', str(repo), 'merge-base',
                       '--is-ancestor', commit, main_ref],
                      stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL).returncode != 0:
        raise ValueError('Commit %s is not on %s.' % (commit, main_ref))


def check_version_consistency(code_version: str, verify_installed: bool,
                              installed_version: 'str | None') -> None:
    parse_version(code_version)
    if verify_installed or installed_version is not None:
        pkg_version = (metadata.version('chopper-autotune')
                       if installed_version is None else installed_version)
        if pkg_version != code_version:
            raise ValueError('Package metadata (%s) does not match chopper_autotune.__version__ (%s).'
                             % (pkg_version, code_version))


def check_tag(repo: Path, tag: str, main_ref: str = 'refs/remotes/origin/main',
              verify_installed: bool = False,
              installed_version: 'str | None' = None,
              source_version: 'str | None' = None) -> 'tuple[str, str | None]':
    if not tag.startswith('v') or not VERSION_RE.fullmatch(tag[1:]):
        raise ValueError('Expected a release tag named vX.Y.Z, got %s.' % tag)
    code_version = chopper_autotune.__version__ if source_version is None else source_version
    check_version_consistency(code_version, verify_installed, installed_version)
    if tag != 'v' + code_version:
        raise ValueError('Tag %s does not match chopper_autotune.__version__ (%s).'
                         % (tag, code_version))
    existing = release_tags(repo)
    if existing and parse_version(code_version) < parse_version(existing[-1][1:]):
        raise ValueError('Tag %s is older than latest release tag %s.' % (tag, existing[-1]))
    tag_ref = 'refs/tags/' + tag
    commit = git(repo, 'rev-parse', '--verify', tag_ref + '^{commit}')
    check_ancestor(repo, commit, main_ref)
    if git(repo, 'cat-file', '-t', tag_ref) == 'tag':
        subject = git(repo, 'for-each-ref', tag_ref, '--format=%(contents:subject)')
        body = git(repo, 'for-each-ref', tag_ref, '--format=%(contents:body)')
        return (subject or tag), (body or None)
    return tag, None


def plan_main_release(repo: Path, commit_ref: str = 'HEAD',
                      main_ref: str = 'refs/remotes/origin/main',
                      verify_installed: bool = False,
                      installed_version: 'str | None' = None,
                      source_version: 'str | None' = None) -> 'tuple[str, str] | None':
    code_version = chopper_autotune.__version__ if source_version is None else source_version
    check_version_consistency(code_version, verify_installed, installed_version)
    commit = git(repo, 'rev-parse', '--verify', commit_ref + '^{commit}')
    head = git(repo, 'rev-parse', '--verify', 'HEAD')
    if commit != head:
        raise ValueError('Checked-out HEAD (%s) differs from target commit (%s).' % (head, commit))
    check_ancestor(repo, commit, main_ref)
    tag = 'v' + code_version
    existing = release_tags(repo)
    if tag in existing:
        return None
    if existing and parse_version(code_version) < parse_version(existing[-1][1:]):
        raise ValueError('Version %s is older than latest release tag %s.'
                         % (code_version, existing[-1]))
    return tag, commit


def write_github_output(path: 'Path | None', **fields: str) -> None:
    if path is None:
        return
    with path.open('a', encoding='utf-8') as out:
        for key, value in fields.items():
            out.write(f'{key}={value}\n')


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('tag', nargs='?')
    parser.add_argument('--from-main', metavar='COMMIT',
                        help='plan an automatic tag and release if __version__ has no tag yet')
    parser.add_argument('--repo', type=Path, default=ROOT)
    parser.add_argument('--main-ref', default='refs/remotes/origin/main')
    parser.add_argument('--verify-installed', action='store_true')
    parser.add_argument('--github-output', type=Path)
    parser.add_argument('--title-out', type=Path)
    parser.add_argument('--notes-out', type=Path)
    args = parser.parse_args(argv)
    if bool(args.tag) == bool(args.from_main):
        parser.error('pass either a TAG argument or --from-main COMMIT')
    try:
        repo = args.repo.resolve()
        if args.from_main:
            planned = plan_main_release(repo, args.from_main, args.main_ref,
                                        verify_installed=args.verify_installed)
            if planned is None:
                write_github_output(args.github_output, should_release='false', tag='', target='')
                print('Tag v%s already exists; skipping release.' % chopper_autotune.__version__)
                return 0
            tag, target = planned
            if args.title_out:
                args.title_out.write_text(tag + '\n', encoding='utf-8')
            write_github_output(args.github_output, should_release='true', tag=tag, target=target)
            print('Planned release %s at %s.' % (tag, target))
            return 0
        title, notes = check_tag(repo, args.tag, args.main_ref,
                                 verify_installed=args.verify_installed)
    except (OSError, subprocess.SubprocessError, UnicodeError, ValueError,
            metadata.PackageNotFoundError) as error:
        print('release check failed: %s' % error, file=sys.stderr)
        return 1
    if args.title_out:
        args.title_out.write_text(title + '\n', encoding='utf-8')
    if args.notes_out and notes:
        args.notes_out.write_text(notes + '\n', encoding='utf-8')
    write_github_output(args.github_output, should_release='true', tag=args.tag, target='')
    print('Verified %s (%s).' % (args.tag, title))
    return 0


if __name__ == '__main__':
    sys.exit(main())
