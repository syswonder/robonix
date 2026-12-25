"""Independent, time-bounded evidence for runtime localization monitoring.

Historical display smoothing never decides whether current scans agree.
No ROS or commands live in this module; callers must validate context again
before claiming a recovery action.
"""
import math
import statistics


class TrustMonitor:
    def __init__(self, threshold=.60, withdraw_after=12., window=7, period=2.):
        self.threshold, self.withdraw_after = threshold, withdraw_after
        self.window, self.period = window, period
        self.context = None
        self.reset(None)

    def reset(self, context):
        self.context = context
        self.history = []
        self.seen = set()
        self.evaluated_at = None
        self.last_decisive_at = None
        self.bad_since = None
        self.insufficient_since = None
        self.seq = 0
        self.withdrawn = self.claimed = False
        self.retry_after = 0.
        self.result = {}

    def due(self, context, now):
        return context != self.context or self.evaluated_at is None or now-self.evaluated_at >= self.period

    def observe(self, context, now, observations, *, reason='', pending=False):
        if context != self.context:
            self.reset(context)
        if self.claimed or not self.due(context, now):
            return dict(self.result)
        self.evaluated_at = now
        self.seq += 1
        distinct = {}
        for row in observations:
            key = row['key']
            if key not in self.seen:
                distinct[key] = row
        fresh = list(distinct.values())
        self.seen.update(distinct)
        if len(self.seen) > 512:
            self.seen = set(distinct)  # Old source data is also rejected by age.
        valid = [r for r in fresh if math.isfinite(r['fit']) and r['fit'] >= 0.]
        good = [r for r in valid if r['fit'] >= self.threshold]
        bad = [r for r in valid if r['fit'] < self.threshold]
        kind = 'good' if len(good) >= 2 else 'bad' if len(bad) >= 2 else 'unknown'
        if not fresh:
            kind = 'pending' if pending else 'stale'
        if reason and not observations:
            kind = 'pending' if pending else 'stale'
        # Sparse fresh data must not disable monitoring indefinitely. Unknown
        # map coverage remains distinct from missing independent observations.
        if fresh and len(fresh) < 2:
            if self.insufficient_since is None:
                self.insufficient_since = now
            kind = 'stale' if now-self.insufficient_since >= 5. else 'pending'
            reason = reason or 'Too few independent scan-time observations.'
        elif fresh:
            self.insufficient_since = None
        fit = statistics.median(r['fit'] for r in valid) if kind in ('good','bad') else None
        if kind in ('good','bad'):
            # An unobserved time interval is not continuous bad evidence.
            if self.last_decisive_at is not None and now-self.last_decisive_at > 2*self.period+.1:
                self.bad_since = None
            self.last_decisive_at = now
            self.history.append(fit)
            del self.history[:-self.window]
        if kind in ('good','unknown'):
            self.bad_since = None
            if kind == 'good':
                self.withdrawn = False
        elif kind in ('bad','stale') and self.bad_since is None:
            self.bad_since = now
        # 'pending' neither reuses a scan nor advances a conviction. Silence
        # becomes stale in the caller and remains protected by the same timer.
        elapsed = max(0.,now-self.bad_since) if self.bad_since is not None else 0.
        actionable = kind in ('bad','stale') and elapsed >= self.withdraw_after and now >= self.retry_after and not self.withdrawn
        self.result = dict(verdict={'good':'ok','bad':'suspect','unknown':'unknown','pending':'unknown','stale':'stale'}[kind],
            kind=kind, threshold=self.threshold, fit=round(fit,3) if fit is not None else None,
            latest=round(valid[-1]['fit'],3) if valid else None,
            smoothed_fit=round(statistics.median(self.history),3) if self.history else None,
            samples=len(self.history), evidence_samples=len(valid), seq=self.seq,
            bad_for_s=round(elapsed,3), recovery_due=actionable,
            detail=reason or ('Two or more independent aligned scans agree.' if kind=='good' else
                             'Two or more independent aligned scans disagree.' if kind=='bad' else
                             'Waiting for consistent independent scan evidence.'),
            evidence=fresh, context=list(context) if context else None)
        if self.withdrawn:
            self.result['withdrawn'] = True
        return dict(self.result)

    def claim(self, context, seq):
        if context != self.context or seq != self.seq or not self.result.get('recovery_due') or self.claimed or self.withdrawn:
            return False
        self.claimed = True
        return True

    def finish(self, context, success, now):
        if context != self.context:
            return
        self.claimed = False
        self.withdrawn = bool(success)
        self.result['withdrawn'] = bool(success)
        self.result['recovery_due'] = False
        if not success:
            self.retry_after = now+self.withdraw_after
