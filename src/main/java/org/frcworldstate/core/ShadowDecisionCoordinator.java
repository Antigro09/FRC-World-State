package org.frcworldstate.core;

import java.util.ArrayList;
import java.util.Comparator;
import java.util.HashMap;
import java.util.HashSet;
import java.util.List;
import java.util.Objects;
import java.util.Optional;
import java.util.Set;
import java.util.function.LongSupplier;
import static org.frcworldstate.core.Geometry.*;

/** Robot-owned shadow diagnostics. No scheduler, follower, networking, model or actuator access.
 * Submit/poll are bounded bookkeeping; one worker owns all candidate planning and validation.
 * This new Java admission interface permits newer publications explicitly. It does not change
 * frc-decision-support/1's strict original/current-request hash gate. */
public final class ShadowDecisionCoordinator implements AutoCloseable {
    public static final int MAX_SOURCE_STAMPS = 8;
    public static final int MAX_ID_CODE_POINTS = 256;
    public enum Kind { PICKUP, SCORE, TRANSIT, HOLD }
    public enum Possession { UNKNOWN, EMPTY, HELD }
    public enum Readiness { UNKNOWN, NOT_READY, READY }
    public enum Status { COMPLETE, STALE, CANCELLED, TIMEOUT, WORKER_FAILED }
    /** UNKNOWN is unavailable evidence, never a measured empty intake or false readiness. */
    public record Sensing(Possession possession, Readiness readiness, long observedUs, String sourceId) {
        public Sensing { Objects.requireNonNull(possession); Objects.requireNonNull(readiness); time(observedUs); boundedId(sourceId); }
    }
    public record Task(String taskId, Kind kind, PlannerBackend.Goal goal,
            List<Long> targetTrackIds, double baseUtility) {
        public Task {
            boundedId(taskId); Objects.requireNonNull(kind);
            if (targetTrackIds.size() > 32) throw new IllegalArgumentException("target capacity");
            targetTrackIds = List.copyOf(targetTrackIds); finite(baseUtility);
            if (targetTrackIds.size() > 32 || new HashSet<>(targetTrackIds).size() != targetTrackIds.size())
                throw new IllegalArgumentException("target capacity/duplicate identity");
            targetTrackIds.forEach(Geometry::time);
            if ((kind == Kind.HOLD) != (goal == null)) throw new IllegalArgumentException("HOLD has no goal; movement requires one");
            if (kind == Kind.PICKUP && targetTrackIds.isEmpty()) throw new IllegalArgumentException("pickup requires persistent targets");
            if (kind == Kind.HOLD && !targetTrackIds.isEmpty()) throw new IllegalArgumentException("HOLD has no target");
        }
        /** One action hypothesis per task; timed actions must be supplied by a separate truthful adapter. */
        public String candidateId() { return taskId; }
        public static Task hold(String taskId, double utility) { return new Task(taskId, Kind.HOLD, null, List.of(), utility); }
    }
    /** All physical, freshness, drift and ranking limits are supplied by the robot/configuration owner.
     * These are shadow feasibility inputs, not qualified physical safety parameters. */
    public record Config(PlannerBackend.Footprint footprint, PlannerBackend.Constraints constraints,
            PlannerBackend.Bounds bounds, long searchBudgetNanos, long maxEgoAgeUs,
            long maxSensingAgeUs, long maxTrackAgeUs, double minConfidence, double maxTrackVarianceM2,
            double travelCostPerM, double switchingCost, double maxStartDisplacementM,
            double maxStartHeadingDriftRad, double maxTargetDisplacementM, Set<String> allowedModes) {
        public Config {
            Objects.requireNonNull(footprint); Objects.requireNonNull(constraints); Objects.requireNonNull(bounds);
            SafetySupervisor.positive(searchBudgetNanos); SafetySupervisor.positive(maxEgoAgeUs);
            SafetySupervisor.positive(maxSensingAgeUs); SafetySupervisor.positive(maxTrackAgeUs);
            nonnegative(minConfidence); nonnegative(maxTrackVarianceM2); nonnegative(travelCostPerM);
            nonnegative(switchingCost); nonnegative(maxStartDisplacementM); nonnegative(maxStartHeadingDriftRad);
            nonnegative(maxTargetDisplacementM);
            if (allowedModes.size() > 8) throw new IllegalArgumentException("mode capacity");
            allowedModes = Set.copyOf(allowedModes);
            if (searchBudgetNanos > 5_000_000_000L || minConfidence > 1 || maxStartHeadingDriftRad > Math.PI || allowedModes.isEmpty())
                throw new IllegalArgumentException("invalid explicit coordinator bounds");
            allowedModes.forEach(ShadowDecisionCoordinator::boundedId);
        }
    }
    public record Request(String requestId, long taskRevision, long contextRevision, long poseHistoryRevision,
            World.WorldSnapshot snapshot, World.RobotFacts facts, Sensing sensing, List<Task> tasks,
            List<PlannerBackend.Obstacle> obstacles, boolean collisionInformationFresh,
            long issuedUs, long validUntilUs, String currentTaskId) {
        public Request {
            boundedId(requestId); time(taskRevision); time(contextRevision); time(poseHistoryRevision);
            Objects.requireNonNull(snapshot); Objects.requireNonNull(facts); Objects.requireNonNull(sensing);
            if (tasks.size() > 8 || obstacles.size() > 4096) throw new IllegalArgumentException("request capacity");
            tasks = List.copyOf(tasks); obstacles = List.copyOf(obstacles); time(issuedUs); time(validUntilUs);
            if (tasks.isEmpty() || tasks.size() > 8 || new HashSet<>(tasks.stream().map(Task::taskId).toList()).size() != tasks.size()
                    || obstacles.size() > 4096 || validUntilUs <= issuedUs)
                throw new IllegalArgumentException("invalid bounded shadow request");
            if (currentTaskId != null) boundedId(currentTaskId);
            boundedSnapshot(snapshot); boundedId(facts.mode());
            if (!snapshot.ego().equals(facts.ego())) throw new IllegalArgumentException("snapshot and authoritative ego differ");
        }
    }
    /** Latest observed inputs, supplied every poll. Publication ID alone is not an invalidation.
     * Source/context/pose corrections need revision changes; target and start drift are also checked. */
    public record Admission(World.WorldSnapshot snapshot, World.RobotFacts facts, Sensing sensing,
            long taskRevision, long contextRevision, long poseHistoryRevision, String currentTaskId,
            boolean collisionInformationFresh) {
        public Admission {
            Objects.requireNonNull(snapshot); Objects.requireNonNull(facts); Objects.requireNonNull(sensing);
            time(taskRevision); time(contextRevision); time(poseHistoryRevision);
            if (currentTaskId != null) boundedId(currentTaskId);
            boundedSnapshot(snapshot); boundedId(facts.mode());
        }
        public static Admission from(Request request) {
            return new Admission(request.snapshot(), request.facts(), request.sensing(), request.taskRevision(),
                    request.contextRevision(), request.poseHistoryRevision(), request.currentTaskId(), request.collisionInformationFresh());
        }
    }
    /** Planner result and geometry are diagnostics only. No timed-command hypothesis is fabricated. */
    public record Ranking(String taskId, Kind kind, boolean eligible, Double score, List<String> reasons,
            Double routeDistanceM, PlannerBackend.Result plannerResult) {
        public Ranking { id(taskId); Objects.requireNonNull(kind); reasons = List.copyOf(reasons); }
    }
    public record Report(long generation, Request request, long generatedUs, Status status,
            String selectedTaskId, List<Ranking> rankings, String detail) {
        public Report { time(generation); Objects.requireNonNull(request); time(generatedUs); Objects.requireNonNull(status); rankings = List.copyOf(rankings); Objects.requireNonNull(detail); }
        public boolean influencesCommands() { return false; }
        public boolean measuredSuccess() { return false; }
    }
    private final Config config;
    private final PlannerBackend backend;
    private final LongSupplier robotTimeUs;
    private record Work(Request request, long startedNanos) {}
    private record SourceIdentity(String source, String boot, String calibration, String mount, String group, double height) {}
    private record SourceProgress(long sequence, long captureUs) {}
    private final LatestWorker<Work, Report> worker;
    private Request latest;
    private long latestGeneration;
    private long lastPollUs = -1;
    private boolean cancelled, closed, clockRolledBack;
    public ShadowDecisionCoordinator(Config config, PlannerBackend backend, LongSupplier robotTimeUs) {
        this.config = Objects.requireNonNull(config); this.backend = Objects.requireNonNull(backend);
        this.robotTimeUs = Objects.requireNonNull(robotTimeUs);
        worker = new LatestWorker<>("world-state-shadow-planner", this::compute);
    }
    /** No solver or network work executes here. Reordered input never cancels healthy pending work. */
    public synchronized long submit(Request request) {
        Objects.requireNonNull(request);
        if (closed) throw new IllegalStateException("closed");
        if (latest != null && request.snapshot().epoch() < latest.snapshot().epoch())
            throw new IllegalArgumentException("older world epoch");
        boolean newEpoch = latest == null || request.snapshot().epoch() != latest.snapshot().epoch();
        if (!newEpoch) {
            if (clockRolledBack) throw new IllegalArgumentException("clock rollback requires a new epoch");
            if (!request.snapshot().field().equals(latest.snapshot().field())
                    || request.snapshot().obstacleMapVersion() < latest.snapshot().obstacleMapVersion()
                    || request.poseHistoryRevision() < latest.poseHistoryRevision())
                throw new IllegalArgumentException("field changed without epoch or map/history regressed");
            if (request.snapshot().id() < latest.snapshot().id() || request.issuedUs() < latest.issuedUs()
                    || request.taskRevision() < latest.taskRevision() || request.contextRevision() < latest.contextRevision())
                throw new IllegalArgumentException("reordered shadow request");
            if (request.equals(latest) && !cancelled) return latestGeneration;
            if (request.requestId().equals(latest.requestId())) throw new IllegalArgumentException("changed request needs a new identity");
        }
        latest = request; cancelled = false;
        if (newEpoch) { lastPollUs = -1; clockRolledBack = false; }
        latestGeneration = worker.submit(new Work(request, System.nanoTime())); return latestGeneration;
    }
    /** Newer snapshots are accepted only through this documented current-state guard. */
    public synchronized Optional<Report> poll(Admission current) {
        Objects.requireNonNull(current); long now = robotTimeUs.getAsLong(); time(now);
        boolean rollback = lastPollUs >= 0 && now < lastPollUs; lastPollUs = now;
        if (rollback) { worker.cancelAll(); cancelled = true; clockRolledBack = true; }
        if (latest == null) return Optional.empty();
        if (cancelled) return Optional.of(new Report(latestGeneration, latest, now, Status.CANCELLED, null, List.of(),
                rollback ? "robot clock rolled backward; new epoch/request required" : "shadow task cancelled"));
        String stale = admissionFailure(latest, current, now);
        if (stale != null) {
            worker.cancelAll(); cancelled = true;
            return Optional.of(new Report(latestGeneration, latest, now, Status.STALE, null, List.of(), stale));
        }
        Optional<LatestWorker.Completion<Report>> completion = worker.poll();
        if (completion.isEmpty()) return Optional.empty();
        var done = completion.orElseThrow();
        if (done.generation() != latestGeneration) return Optional.empty();
        if (!done.error().isEmpty() || done.result() == null)
            return Optional.of(new Report(latestGeneration, latest, now, Status.WORKER_FAILED, holdTask(latest), List.of(),
                    "planning worker failed; diagnostic HOLD only: " + done.error()));
        Report report = done.result();
        if (report.generation() != latestGeneration || !report.request().equals(latest) || report.generatedUs() > now)
            return Optional.of(new Report(latestGeneration, latest, now, Status.STALE, null, List.of(), "completion identity/time mismatch"));
        if (report.rankings().stream().anyMatch(r -> r.plannerResult() != null && r.plannerResult().status() == PlannerBackend.Status.SUCCESS
                && now >= r.plannerResult().validUntilUs()))
            return Optional.of(new Report(latestGeneration, latest, now, Status.STALE, null, List.of(), "planner evidence expired"));
        Request currentView = new Request(latest.requestId(), current.taskRevision(), current.contextRevision(), current.poseHistoryRevision(),
                current.snapshot(), current.facts(), current.sensing(), latest.tasks(), latest.obstacles(), current.collisionInformationFresh(),
                latest.issuedUs(), latest.validUntilUs(), current.currentTaskId());
        for (Ranking row : report.rankings()) {
            if (!row.eligible() || row.kind() == Kind.HOLD) continue;
            Task task = latest.tasks().stream().filter(t -> t.taskId().equals(row.taskId())).findFirst().orElseThrow();
            if (!eligibility(task, currentView, now).isEmpty())
                return Optional.of(new Report(latestGeneration, latest, now, Status.STALE, null, List.of(), "current measured prerequisites unavailable"));
        }
        return Optional.of(report);
    }
    public Optional<Report> poll(Request current) { return poll(Admission.from(current)); }
    public synchronized void cancel() { cancelled = true; worker.cancelAll(); }
    public LatestWorker.Metrics metrics() { return worker.metrics(); }
    @Override public synchronized void close() { closed = true; cancelled = true; worker.close(); }
    /** Convert robot-relative measured speeds exactly once, at the robot facts boundary. */
    public static World.EgoState egoFromBody(long timeUs, Pose2 fieldPose, double vxMps, double vyMps,
            double omegaRadps, Uncertainty uncertainty, boolean localizationValid) {
        return new World.EgoState(timeUs, fieldPose, new Velocity2(new Vec2(vxMps, vyMps).rotate(fieldPose.headingRad()), omegaRadps), uncertainty, localizationValid);
    }
    private Report compute(LatestWorker.Job<Work> job) {
        Request request = job.request().request(); long started = job.request().startedNanos(); long now = robotTimeUs.getAsLong();
        PlannerBackend.SearchBudget budget = new PlannerBackend.SearchBudget(started, config.searchBudgetNanos());
        List<Ranking> rankings = new ArrayList<>();
        for (Task task : request.tasks()) {
            if (job.cancellation().cancelled()) return report(job, now, Status.CANCELLED, List.of(), "superseded during candidate evaluation");
            if (budget.expired(System.nanoTime())) return report(job, now, Status.TIMEOUT, List.of(), "shared candidate planning budget expired");
            now = robotTimeUs.getAsLong();
            if (now < request.issuedUs() || now >= request.validUntilUs()) return report(job, now, Status.STALE, List.of(), "request outside robot-clock validity");
            List<String> reasons = eligibility(task, request, now);
            PlannerBackend.Result result = null; Double distance = null;
            if (reasons.isEmpty() && task.kind() != Kind.HOLD) {
                PlannerBackend.Request plan = new PlannerBackend.Request(request.requestId() + ":plan:" + task.taskId(), task.taskId(),
                        request.snapshot().epoch(), request.snapshot().id(), request.snapshot().obstacleMapVersion(), request.snapshot().field(),
                        request.facts().ego().fieldPose(), request.facts().ego().fieldVelocity(), task.goal(), config.footprint(),
                        config.constraints(), config.bounds(), request.obstacles(), request.issuedUs(), request.validUntilUs(), budget,
                        () -> job.cancellation().cancelled() || Thread.currentThread().isInterrupted());
                try {
                    result = PlannerValidation.validate(plan, backend.plan(plan), request.snapshot(), request.snapshot().epoch(),
                            request.snapshot().obstacleMapVersion(), robotTimeUs.getAsLong());
                    if (result.status() != PlannerBackend.Status.SUCCESS) reasons.add("planner-" + result.status());
                    else {
                        double length = 0;
                        for (int i = 1; i < result.path().points().size(); i++) {
                            if (job.cancellation().cancelled()) return report(job, now, Status.CANCELLED, List.of(), "cancelled during scoring");
                            if (budget.expired(System.nanoTime())) return report(job, now, Status.TIMEOUT, List.of(), "scoring exceeded shared budget");
                            length += result.path().points().get(i).position().subtract(result.path().points().get(i - 1).position()).norm();
                        }
                        distance = finite(length);
                    }
                } catch (RuntimeException failure) { reasons.add("planner-failed-" + failure.getClass().getSimpleName()); }
            }
            Double score = reasons.isEmpty() ? task.baseUtility() - config.travelCostPerM() * (distance == null ? 0 : distance)
                    - (request.currentTaskId() != null && !request.currentTaskId().equals(task.taskId()) ? config.switchingCost() : 0) : null;
            if (score != null && !Double.isFinite(score)) { reasons.add("score-overflow"); score = null; }
            rankings.add(new Ranking(task.taskId(), task.kind(), reasons.isEmpty(), score, reasons, distance, result));
        }
        now = robotTimeUs.getAsLong();
        if (job.cancellation().cancelled()) return report(job, now, Status.CANCELLED, List.of(), "cancelled before diagnostic publication");
        if (now < request.issuedUs() || now >= request.validUntilUs()) return report(job, now, Status.STALE, List.of(), "request expired before publication");
        if (budget.expired(System.nanoTime())) return report(job, now, Status.TIMEOUT, List.of(), "shared budget expired before publication");
        // Feedback/targets can age during sequential planning; recheck all candidates before selecting.
        for (int i = 0; i < rankings.size(); i++) {
            Ranking row = rankings.get(i); List<String> expired = eligibility(request.tasks().get(i), request, now);
            if (row.eligible() && !expired.isEmpty()) rankings.set(i, new Ranking(row.taskId(), row.kind(), false, null, expired, row.routeDistanceM(), row.plannerResult()));
        }
        return report(job, now, Status.COMPLETE, rankings, "geometric shadow feasibility and deterministic utility; no execution or learned authority");
    }
    private Report report(LatestWorker.Job<Work> job, long now, Status status, List<Ranking> rankings, String detail) {
        rankings = new ArrayList<>(rankings);
        rankings.sort(Comparator.comparing((Ranking r) -> !r.eligible()).thenComparingDouble(r -> r.score() == null ? 0 : -r.score()).thenComparing(Ranking::taskId));
        String selected = status == Status.COMPLETE ? rankings.stream().filter(Ranking::eligible).map(Ranking::taskId).findFirst().orElse(null) : null;
        return new Report(job.generation(), job.request().request(), Math.max(0, now), status, selected, rankings, detail);
    }
    private List<String> eligibility(Task task, Request request, long now) {
        List<String> reasons = new ArrayList<>(); var facts = request.facts();
        if (facts.driverCancel()) reasons.add("driver-cancel");
        if (task.kind() == Kind.HOLD) return reasons;
        if (!facts.enabled() || !facts.dsConnected() || !facts.commandAuthority() || !config.allowedModes().contains(facts.mode())) reasons.add("authority-unavailable");
        if (!facts.ego().localizationValid() || !SafetySupervisor.fresh(facts.ego().timeUs(), now, config.maxEgoAgeUs())) reasons.add("ego-unavailable");
        if (!request.collisionInformationFresh()) reasons.add("collision-coverage-unavailable");
        if (request.obstacles().stream().anyMatch(o -> o.validUntilUs() < request.validUntilUs())) reasons.add("obstacle-horizon-too-short");
        if (task.kind() == Kind.PICKUP || task.kind() == Kind.SCORE) {
            var sensing = request.sensing();
            if (!facts.requiredSensingFresh() || !SafetySupervisor.fresh(sensing.observedUs(), now, config.maxSensingAgeUs())
                    || !SafetySupervisor.fresh(facts.sensingTimeUs(), now, config.maxSensingAgeUs())) reasons.add("measured-sensing-unavailable");
            if (sensing.readiness() != Readiness.READY || !facts.mechanismReady()) reasons.add("readiness-unavailable");
            Possession wanted = task.kind() == Kind.PICKUP ? Possession.EMPTY : Possession.HELD;
            if (sensing.possession() != wanted) reasons.add("possession-prerequisite");
            if (sensing.possession() != Possession.UNKNOWN && facts.possessionVerified() != (sensing.possession() == Possession.HELD)) reasons.add("possession-facts-disagree");
        }
        for (long id : task.targetTrackIds()) {
            var track = track(request.snapshot(), id);
            if (track == null || !eligibleTrack(track, now)) reasons.add("target-unavailable:" + id);
        }
        return reasons;
    }
    private boolean eligibleTrack(World.ObjectTrack track, long now) {
        return track.lifecycle() != World.TrackLifecycle.TENTATIVE && track.estimateUs() <= now
                && SafetySupervisor.fresh(track.lastMeasurementUs(), now, config.maxTrackAgeUs())
                && track.confidence() >= config.minConfidence() && track.uncertainty().maxVariance() <= config.maxTrackVarianceM2();
    }
    private String admissionFailure(Request original, Admission current, long now) {
        var old = original.snapshot(); var live = current.snapshot();
        if (now < original.issuedUs() || now >= original.validUntilUs()) return "request expired/future";
        if (old.epoch() != live.epoch() || old.obstacleMapVersion() != live.obstacleMapVersion() || !old.field().equals(live.field())
                || current.taskRevision() != original.taskRevision() || current.contextRevision() != original.contextRevision()
                || current.poseHistoryRevision() != original.poseHistoryRevision() || !Objects.equals(current.currentTaskId(), original.currentTaskId()))
            return "epoch/map/field/task/context/pose-history changed";
        if (live.id() < old.id() || live.ego().timeUs() < old.ego().timeUs() || !live.ego().equals(current.facts().ego())) return "current snapshot/ego regressed or disagrees";
        var before = original.facts(); var after = current.facts();
        if (after.driverCancel() || after.enabled() != before.enabled() || after.dsConnected() != before.dsConnected()
                || after.commandAuthority() != before.commandAuthority() || !after.mode().equals(before.mode())
                || after.requiredSensingFresh() != before.requiredSensingFresh() || after.mechanismReady() != before.mechanismReady()
                || after.possessionVerified() != before.possessionVerified() || after.ego().localizationValid() != before.ego().localizationValid()
                || current.collisionInformationFresh() != original.collisionInformationFresh()
                || current.sensing().possession() != original.sensing().possession() || current.sensing().readiness() != original.sensing().readiness()
                || !current.sensing().sourceId().equals(original.sensing().sourceId())) return "authoritative sensing/authority/source changed";
        if (!SafetySupervisor.fresh(live.ego().timeUs(), now, config.maxEgoAgeUs())) return "latest ego stale/future";
        if (live.ego().fieldPose().position().subtract(old.ego().fieldPose().position()).norm() > config.maxStartDisplacementM()
                || Math.abs(angle(live.ego().fieldPose().headingRad() - old.ego().fieldPose().headingRad())) > config.maxStartHeadingDriftRad()) return "start drift exceeds shadow admission bound";
        if (current.sensing().possession() != Possession.UNKNOWN || current.sensing().readiness() != Readiness.UNKNOWN)
            if (!SafetySupervisor.fresh(current.sensing().observedUs(), now, config.maxSensingAgeUs())
                    || current.sensing().observedUs() < original.sensing().observedUs()
                    || after.sensingTimeUs() < before.sensingTimeUs()) return "current measured sensing stale/future/regressed";
        Set<Long> targets = new HashSet<>(); original.tasks().forEach(t -> targets.addAll(t.targetTrackIds()));
        for (long id : targets) {
            var previous = track(old, id); var currentTrack = track(live, id);
            if (previous != null && previous.estimateUs() > original.issuedUs()) return "original target estimate was future at issuance:" + id;
            if (previous == null || !eligibleTrack(previous, original.issuedUs())) continue;
            if (currentTrack == null || !eligibleTrack(currentTrack, now)
                    || currentTrack.lastMeasurementUs() < previous.lastMeasurementUs() || currentTrack.estimateUs() < previous.estimateUs()
                    || !currentTrack.objectClass().equals(previous.objectClass()) || !sources(previous).equals(sources(currentTrack))
                    || sourceProgressRegressed(previous, currentTrack)
                    || currentTrack.positionM().subtract(previous.positionM()).norm() > config.maxTargetDisplacementM()) return "current target/source/freshness changed:" + id;
        }
        return null;
    }
    /** WorldEngine retains eight stamps per track; reject larger external snapshots before poll-time work. */
    private static void boundedSnapshot(World.WorldSnapshot snapshot) {
        boundedId(snapshot.field().season()); boundedId(snapshot.field().mapId()); boundedId(snapshot.field().geometryRevision());
        var identities = new HashMap<Long, World.ObjectTrack>();
        for (var track : snapshot.tracks()) {
            var previous = identities.putIfAbsent(track.id(), track);
            if (previous != null && !previous.equals(track))
                throw new IllegalArgumentException("conflicting duplicate persistent track identity " + track.id());
            boundedId(track.objectClass());
            if (track.provenance().size() > MAX_SOURCE_STAMPS) throw new IllegalArgumentException("shadow source provenance capacity");
            for (var stamp : track.provenance()) {
                boundedId(stamp.sourceId()); boundedId(stamp.bootId()); boundedId(stamp.calibrationRevision());
                boundedId(stamp.mountRevision()); boundedId(stamp.correlationGroup());
            }
        }
    }
    private static void boundedId(String value) {
        id(value);
        if (value.length() > 2 * MAX_ID_CODE_POINTS || value.codePointCount(0, value.length()) > MAX_ID_CODE_POINTS)
            throw new IllegalArgumentException("shadow identity capacity");
    }
    private static Set<SourceIdentity> sources(World.ObjectTrack track) {
        Set<SourceIdentity> identities = new HashSet<>();
        for (var stamp : track.provenance()) identities.add(new SourceIdentity(stamp.sourceId(), stamp.bootId(), stamp.calibrationRevision(),
                stamp.mountRevision(), stamp.correlationGroup(), stamp.targetHeightM()));
        return identities;
    }
    private static java.util.Map<SourceIdentity, SourceProgress> sourceProgress(World.ObjectTrack track) {
        var progress = new HashMap<SourceIdentity, SourceProgress>();
        for (var stamp : track.provenance()) {
            var identity = new SourceIdentity(stamp.sourceId(), stamp.bootId(), stamp.calibrationRevision(),
                    stamp.mountRevision(), stamp.correlationGroup(), stamp.targetHeightM());
            progress.merge(identity, new SourceProgress(stamp.sequence(), stamp.captureUs()),
                    (a, b) -> new SourceProgress(Math.max(a.sequence(), b.sequence()), Math.max(a.captureUs(), b.captureUs())));
        }
        return progress;
    }
    /** Compare each retained source high-water mark; normal provenance-tail eviction does not regress it. */
    private static boolean sourceProgressRegressed(World.ObjectTrack previous, World.ObjectTrack current) {
        var old = sourceProgress(previous); var live = sourceProgress(current);
        for (var entry : old.entrySet()) {
            var progress = live.get(entry.getKey());
            if (progress == null || progress.sequence() < entry.getValue().sequence()
                    || progress.captureUs() < entry.getValue().captureUs()) return true;
        }
        return false;
    }
    private static World.ObjectTrack track(World.WorldSnapshot snapshot, long id) {
        return snapshot.tracks().stream().filter(t -> t.id() == id).findFirst().orElse(null);
    }
    private static String holdTask(Request request) { return request.tasks().stream().filter(t -> t.kind() == Kind.HOLD).map(Task::taskId).findFirst().orElse(null); }
}
