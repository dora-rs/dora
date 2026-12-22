// Weekly assignee check-in for issues.
//
// Contributors can assign themselves to issues (`@dora-bot assign me`), and
// work sometimes stalls without anyone noticing. Once a week, this script
// looks at every open, assigned issue and, per assignee:
//
//   1. does nothing if the assignee was active on the issue in the last week,
//   2. otherwise posts a friendly check-in comment that pings them, and
//   3. unassigns them if they still haven't been active a week after that.
//
// "Active" means any of: being (re-)assigned, commenting on the issue,
// pushing a commit that references it, or a pull request of theirs that
// references it being updated. An assignee with an *open* pull request that
// references the issue is never pinged: the work has moved to the PR.
//
// Maintainers (write access or higher) and issues carrying one of
// `SKIP_LABELS` are left alone.
//
// State lives entirely in the issue: the check-in comment carries a hidden
// marker, so nothing needs to be stored between runs.

const INACTIVE_DAYS = 7;
// The reply window is a little shorter than a week so that the next weekly
// run acts on it even when GitHub delays a scheduled run by a few hours.
// Both values assume the weekly cron in `.github/workflows/dora-bot-assign.yml`.
const REPLY_WINDOW_DAYS = 6;
const SKIP_LABELS = ['keep-assigned', 'blocked'];
const BOT_LOGIN = 'github-actions[bot]';
const DAY_MS = 24 * 60 * 60 * 1000;

const marker = (login) => `<!-- dora-bot:assignee-checkin @${login} -->`;

const sameUser = (a, b) => (a || '').toLowerCase() === (b || '').toLowerCase();
const time = (s) => (s ? Date.parse(s) : 0);

/**
 * Decides what to do for one assignee of one issue, given the issue timeline.
 * Pure function (exported) so the rules can be checked without the GitHub API.
 *
 * Returns `{ action: 'none' | 'checkin' | 'unassign', reason }`.
 */
function decide(login, timeline, now) {
  let lastActivity = 0;
  let lastCheckin = 0;

  for (const ev of timeline) {
    const at = time(ev.created_at);
    let activity = 0;
    switch (ev.event) {
      case 'assigned':
        if (sameUser(ev.assignee?.login, login)) activity = at;
        break;
      case 'commented':
        if (sameUser(ev.user?.login, login)) {
          activity = at;
        } else if (sameUser(ev.user?.login, BOT_LOGIN) && (ev.body || '').includes(marker(login))) {
          lastCheckin = Math.max(lastCheckin, at);
        }
        break;
      case 'referenced':
        // A commit that mentions the issue.
        if (sameUser(ev.actor?.login, login)) activity = at;
        break;
      case 'cross-referenced': {
        const src = ev.source?.issue;
        if (!src?.pull_request || !sameUser(src.user?.login, login)) break;
        if (src.state === 'open') {
          return { action: 'none', reason: `has open PR #${src.number}` };
        }
        activity = Math.max(time(src.updated_at), at);
        break;
      }
    }
    lastActivity = Math.max(lastActivity, activity);
  }

  if (now - lastActivity < INACTIVE_DAYS * DAY_MS) {
    return { action: 'none', reason: 'recently active' };
  }
  if (lastCheckin > lastActivity) {
    if (now - lastCheckin >= REPLY_WINDOW_DAYS * DAY_MS) {
      return { action: 'unassign', reason: 'no reply to check-in' };
    }
    return { action: 'none', reason: 'waiting for reply to check-in' };
  }
  return { action: 'checkin', reason: `inactive for ${INACTIVE_DAYS}+ days` };
}

const checkinBody = (login) => `${marker(login)}
Hi @${login} 👋 this is a friendly weekly check-in from dora-bot.

You're assigned to this issue, but we haven't seen activity from you here in about a week. Are you still working on it? A short status update in a comment is all we need: progress, blockers, and questions are all welcome.

If we don't hear from you within a week, we'll unassign you so that others can pick the issue up. That's completely fine, and you can always reassign yourself later with \`@dora-bot assign me\`. If you already know you won't continue, you can comment \`@dora-bot unassign me\`.`;

const unassignBody = (login) => `Hi @${login}, we didn't hear back after last week's check-in, so we've unassigned you to give others a chance to pick this issue up. Thanks for your interest in it!

If you'd like to continue, just comment \`@dora-bot assign me\` and you'll be assigned again. If you have work in progress, opening a draft pull request that references this issue is a great way to share it.`;

module.exports = async ({ github, context, core, dryRun }) => {
  const { owner, repo } = context.repo;
  const now = Date.now();
  const permissionCache = new Map();

  async function isMaintainer(login) {
    if (!permissionCache.has(login)) {
      let permission = 'none';
      try {
        const { data } = await github.rest.repos.getCollaboratorPermissionLevel({ owner, repo, username: login });
        permission = data.permission;
      } catch (err) {
        if (err.status !== 404) throw err;
      }
      permissionCache.set(login, permission === 'admin' || permission === 'write');
    }
    return permissionCache.get(login);
  }

  const issues = await github.paginate(github.rest.issues.listForRepo, {
    owner,
    repo,
    state: 'open',
    assignee: '*',
    per_page: 100,
  });

  let checkins = 0;
  let unassigned = 0;

  for (const issue of issues) {
    // The issues endpoint also returns pull requests; their assignees are reviewers/owners, not claims.
    if (issue.pull_request || issue.locked) continue;
    const labels = issue.labels.map((l) => l.name);
    const skipLabel = labels.find((l) => SKIP_LABELS.includes(l));
    if (skipLabel) {
      core.info(`#${issue.number}: skipped (label '${skipLabel}')`);
      continue;
    }

    let timeline = null;
    for (const { login } of issue.assignees) {
      if (await isMaintainer(login)) {
        core.info(`#${issue.number} @${login}: skipped (maintainer)`);
        continue;
      }
      timeline ??= await github.paginate(github.rest.issues.listEventsForTimeline, {
        owner,
        repo,
        issue_number: issue.number,
        per_page: 100,
      });

      const { action, reason } = decide(login, timeline, now);
      core.info(`#${issue.number} @${login}: ${action} (${reason})${dryRun && action !== 'none' ? ' [dry run]' : ''}`);
      if (dryRun || action === 'none') continue;

      if (action === 'checkin') {
        await github.rest.issues.createComment({ owner, repo, issue_number: issue.number, body: checkinBody(login) });
        checkins++;
      } else {
        await github.rest.issues.removeAssignees({ owner, repo, issue_number: issue.number, assignees: [login] });
        await github.rest.issues.createComment({ owner, repo, issue_number: issue.number, body: unassignBody(login) });
        unassigned++;
      }
    }
  }

  core.info(`Posted ${checkins} check-in(s), unassigned ${unassigned} assignee(s).`);
};

module.exports.decide = decide;
module.exports.marker = marker;
