"""Verify a release tag against package version and main branch, and extract release notes."""
from __future__ import annotations

import argparse
from importlib import metadata
from pathlib import Path
import re
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
try:
    import chopper_autotune
finally:
    sys.path.pop(0)


def git(repo: Path, *args: str) -> str:
    return subprocess.check_output(['git', '--no-optional-locks', '-C', str(repo), *args],
                                   text=True).strip()


def check_tag(repo: Path, tag: str, main_ref: str = 'refs/remotes/origin/main',
              verify_installed: bool = False,
              installed_version: 'str | None' = None,
              source_version: 'str | None' = None) -> 'tuple[str, str | None]':
    if not re.fullmatch(r'v[0-9]+\.[0-9]+\.[0-9]+', tag):
        raise ValueError('Expected a release tag named vX.Y.Z, got %s.' % tag)
    code_version = chopper_autotune.__version__ if source_version is None else source_version
    if tag != 'v' + code_version:
        raise ValueError('Tag %s does not match chopper_autotune.__version__ (%s).'
                         % (tag, code_version))
    if verify_installed or installed_version is not None:
        pkg_version = (metadata.version('chopper-autotune')
                       if installed_version is None else installed_version)
        if tag != 'v' + pkg_version:
            raise ValueError('Tag %s does not match installed package metadata (%s).'
                             % (tag, pkg_version))
    tag_ref = 'refs/tags/' + tag
    commit = git(repo, 'rev-parse', '--verify', tag_ref + '^{commit}')
    if subprocess.run(['git', '--no-optional-locks', '-C', str(repo), 'merge-base',
                       '--is-ancestor', commit, main_ref],
                      stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL).returncode != 0:
        raise ValueError('Tagged commit %s is not on %s.' % (commit, main_ref))
    if git(repo, 'cat-file', '-t', tag_ref) == 'tag':
        subject = git(repo, 'for-each-ref', tag_ref, '--format=%(contents:subject)')
        body = git(repo, 'for-each-ref', tag_ref, '--format=%(contents:body)')
        return (subject or tag), (body or None)
    return tag, None


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('tag')
    parser.add_argument('--repo', type=Path, default=ROOT)
    parser.add_argument('--main-ref', default='refs/remotes/origin/main')
    parser.add_argument('--verify-installed', action='store_true')
    parser.add_argument('--title-out', type=Path)
    parser.add_argument('--notes-out', type=Path)
    args = parser.parse_args(argv)
    try:
        title, notes = check_tag(args.repo.resolve(), args.tag, args.main_ref,
                                 verify_installed=args.verify_installed)
    except (OSError, subprocess.SubprocessError, UnicodeError, ValueError,
            metadata.PackageNotFoundError) as error:
        print('release check failed: %s' % error, file=sys.stderr)
        return 1
    if args.title_out:
        args.title_out.write_text(title + '\n', encoding='utf-8')
    if args.notes_out and notes:
        args.notes_out.write_text(notes + '\n', encoding='utf-8')
    print('Verified %s (%s).' % (args.tag, title))
    return 0


if __name__ == '__main__':
    sys.exit(main())
