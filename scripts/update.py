"""Install a fresh clone or advance a clean main branch to the fetched revision."""

import os
from pathlib import Path
import subprocess
import tempfile

ORIGIN = 'https://github.com/anton-vinogradov/chopper-autotune.git'


def git(repo, *args):
    return subprocess.check_output(['git', '--no-optional-locks', '-C', repo, *args],
                                   text=True).rstrip('\n')


def checkout(repo):
    if Path(git(repo, 'rev-parse', '--show-toplevel')).resolve() != repo:
        raise RuntimeError('%s is not the Git repository root.' % repo)
    if git(repo, 'remote', 'get-url', '--all', 'origin') not in (ORIGIN, ORIGIN.removesuffix('.git')):
        raise RuntimeError('Check the origin URL in %s. Expected %s.' % (repo, ORIGIN))
    if git(repo, 'branch', '--show-current') != 'main':
        raise RuntimeError('Expected the main branch in %s. Your branch was left in place.' % repo)
    git_dir = Path(git(repo, 'rev-parse', '--absolute-git-dir'))
    for operation in ('MERGE_HEAD', 'CHERRY_PICK_HEAD', 'REVERT_HEAD', 'REBASE_HEAD',
                      'rebase-apply', 'rebase-merge', 'BISECT_LOG', 'sequencer', 'index.lock'):
        if (git_dir / operation).exists():
            raise RuntimeError('Finish the Git operation in %s first (%s).' % (repo, operation))
    # Git omits edits to these paths from status, even on a clean-looking branch.
    entries = git(repo, 'ls-files', '-v', '-z').split('\0')
    if any(entry and (entry[0] == 'S' or entry[0].islower()) for entry in entries):
        raise RuntimeError('Git hides changes with skip-worktree or assume-unchanged. '
                           'Check git ls-files -v in %s.' % repo)
    if git(repo, 'status', '--porcelain', '--untracked-files=all', '--ignore-submodules=none'):
        raise RuntimeError('Local changes in %s. Review git status before updating.' % repo)
    return git(repo, 'rev-parse', '--verify', 'HEAD')


def prepare(repo, remove, check_idle):
    if not repo.exists():
        if remove:
            raise RuntimeError('Nothing to uninstall at %s.' % repo)
        with tempfile.TemporaryDirectory(dir=repo.parent) as folder:
            clone = Path(folder) / repo.name
            subprocess.run(['git', 'clone', '--branch', 'main', '--single-branch', ORIGIN, clone],
                           check=True)
            revision = checkout(clone)
            if revision != git(clone, 'rev-parse', '--verify', 'refs/remotes/origin/main'):
                raise RuntimeError('The new clone is not on origin/main.')
            check_idle()
            if os.path.lexists(repo):
                raise RuntimeError('%s appeared during the download. Check it before retrying.' % repo)
            clone.rename(repo)
        print('Cloned %s at %s.' % (repo, revision))
    else:
        before = checkout(repo)
        # Fetch the verified remote branch, regardless of the local tracking branch.
        git(repo, 'fetch', '--no-tags', 'origin', 'refs/heads/main')
        revision = git(repo, 'rev-parse', '--verify', 'FETCH_HEAD')
        if git(repo, 'merge-base', before, revision) != before:
            raise RuntimeError('Your main branch has its own commits. Check git log in %s.' % repo)
        check_idle()
        if checkout(repo) != before:
            raise RuntimeError('HEAD changed during the download. Check git status in %s.' % repo)
        if remove:
            return
        if before != revision:
            git(repo, '-c', 'merge.autoStash=false', 'merge', '--ff-only',
                '--no-overwrite-ignore', revision)
            print('Updated %s from %s to %s.' % (repo, before, revision))
    try:
        check_idle()
    except (OSError, RuntimeError):
        print('Setup has not run. When idle, retry with bash ~/chopper-autotune/scripts/get.sh.')
        raise
    if checkout(repo) != revision:
        raise RuntimeError('HEAD does not match the downloaded commit. Check git status in %s.' % repo)
