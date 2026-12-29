// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the STEP file body reader in SolidCore's solidcore-step/src/topology.rs.

using System.Collections.Immutable;
using System.Globalization;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Record.Step;
using static TedToolkit.Geometry.Record.Step.StepParameter;

namespace TedToolkit.Geometry.Convert.Step;

/// <summary>One local body imported from a STEP exchange.</summary>
/// <param name="EntityId">The entity read into this body. A mixed surface model may yield its shell IDs.</param>
/// <param name="SourceEntityId">The enclosing solid or surface model entity.</param>
/// <param name="RepresentationContextId">The representation context, or null when using default units.</param>
/// <param name="Name">The body name, falling back to its product name when empty.</param>
/// <param name="ProductName">The associated product name, if known.</param>
/// <param name="Record">The local B-rep geometry in millimeters.</param>
/// <param name="FaceOrigins">The original face entity IDs in the record's face order.</param>
/// <param name="ToleranceMillimeters">The working tolerance used for the body.</param>
/// <param name="Notes">Diagnostics for topology repair, measured edge gaps and feature-based tolerance adjustment.</param>
public sealed partial record StepImportedBody(ulong EntityId, ulong SourceEntityId, ulong? RepresentationContextId, string Name,
    string? ProductName, BrepRecord Record, ImmutableArray<ulong> FaceOrigins, double ToleranceMillimeters,
    ImmutableArray<string> Notes)
{
    /// <summary>The associated product's part number, or an empty string when none is usable.</summary>
    public string PartNumber { get; init; } = "";

    /// <summary>The associated product's revision, or an empty string when none is usable.</summary>
    public string Revision { get; init; } = "";
}

/// <summary>A STEP body that could not be imported.</summary>
/// <param name="EntityId">The solid, surface model, or split shell that failed.</param>
/// <param name="SourceEntityId">The enclosing solid or surface model.</param>
/// <param name="Message">The geometry reader's reason for the failure.</param>
public sealed record StepBodyFailure(ulong EntityId, ulong SourceEntityId, string Message);

/// <summary>The successful and unsuccessful local body reads from one STEP exchange.</summary>
public sealed record StepBodyImport(ImmutableArray<StepImportedBody> Bodies, ImmutableArray<StepBodyFailure> Failures);

public sealed partial class StepGeometryReader
{
    private const int MaximumImportedBodies = 100_000;
    private const int MaximumFacesPerImportedBody = 500_000;
    private const int MaximumFacesPerImport = 5_000_000;
    private const int MaximumSliverRepairAttempts = 8;
    private const double DefaultImportTolerance = 1e-3;
    private const double MinimumImportTolerance = 1e-7;
    private const double MaximumImportTolerance = 1;
    private double FinerReadStatedTolerance { get; init; }

    /// <summary>Imports the local geometry of every solid and shell-based surface model in the exchange.</summary>
    /// <param name="exchange">The parsed Part 21 exchange.</param>
    /// <returns>Successful bodies and individual failure reasons in source item order.</returns>
    /// <remarks>
    /// Bodies use their representation's units without applying assembly placement. Closed shells of a mixed
    /// surface model precede its open shells. A refused narrow face of a closed shell can be removed if its paired
    /// sides can be sewed within the file's working tolerance. Use <see cref="GetUnlistedBodyIds"/> and <see cref="ReadBody"/>
    /// to read standalone shells and faces.
    /// </remarks>
    /// <exception cref="ArgumentNullException">The exchange is null.</exception>
    public static StepBodyImport ReadSolids(StepExchange exchange)
    {
        ArgumentNullException.ThrowIfNull(exchange);
        var index = new StepImportIndex(exchange);
        var items = new List<StepImportItem>();
        foreach (var source in exchange.Entities.Values.Where(entity => BodyOrder(entity.Name) == 0))
            foreach (var item in ReadImportItems(exchange, source))
            {
                index.Inherit(item);
                items.Add(item);
            }

        var bodies = ImmutableArray.CreateBuilder<StepImportedBody>();
        var failures = ImmutableArray.CreateBuilder<StepBodyFailure>();
        var readers = new Dictionary<ulong, StepGeometryReader>();
        StepGeometryReader? defaults = null;
        var remaining = MaximumFacesPerImport;
        for (var i = 0; i < items.Count; i++)
        {
            var item = items[i];
            if (i >= MaximumImportedBodies)
            {
                failures.Add(new(item.EntityId, item.SourceId, $"The exchange exceeds {MaximumImportedBodies} bodies."));
                continue;
            }
            var contextId = index.GetContext(item.EntityId);
            var trace = new StepImportTrace(remaining);
            try
            {
                StepGeometryReader reader;
                if (contextId is not { } id)
                    reader = defaults ??= CreateReader(new());
                else if (!readers.TryGetValue(id, out reader!))
                    readers[id] = reader = CreateReader(StepRepresentationContext.Read(exchange, id));
                var (record, tolerance, notes) = reader.ReadAtFeatureTolerance(
                    (at, attempt) => at.ReadImportBody(item, attempt), ref trace);
                var product = index.GetProduct(item.EntityId);
                var name = TextAt(exchange.Entities[item.EntityId], 0);
                bodies.Add(new(item.EntityId, item.SourceId, contextId, name.Length == 0 ? product?.Name ?? "" : name,
                    product?.Name, record, trace.FaceOrigins.ToImmutable(), tolerance, notes)
                {
                    PartNumber = product?.PartNumber ?? "",
                    Revision = product?.Revision ?? "",
                });
            }
            catch (Exception exception) when (IsImportFailure(exception))
            {
                failures.Add(new(item.EntityId, item.SourceId, exception.Message));
            }
            finally
            {
                remaining = trace.Remaining;
            }
        }
        return new(bodies.ToImmutable(), failures.ToImmutable());

        StepGeometryReader CreateReader(StepRepresentationContext context) => new(exchange, ImportContext(context), protectedEdgeEnds: null);
    }

    private static StepRepresentationContext ImportContext(StepRepresentationContext context) => context with
    {
        DistanceUncertaintyMillimeters = Math.Clamp(context.DistanceUncertaintyMillimeters ?? DefaultImportTolerance,
            MinimumImportTolerance, MaximumImportTolerance),
    };

    private (BrepRecord Record, double Tolerance, ImmutableArray<string> Notes) ReadAtFeatureTolerance(
        Func<StepGeometryReader, StepImportTrace, BrepRecord> read, ref StepImportTrace trace)
    {
        var stated = Context.DistanceUncertaintyMillimeters!.Value;
        var initialBudget = trace.Remaining;
        var record = ReadWithSliverRepair(read, ref trace);
        if (trace.RemovedSlivers.Count != 0)
        {
            var notes = trace.RemovedSlivers.Select(id =>
                FormattableString.Invariant($"Collapsed the narrow bounds of refused STEP face #{id}.")).ToImmutableArray();
            return (record, stated, trace.WithGeometryNotes(notes, stated));
        }
        if (FindFinerTolerance(record, stated, out var shortest) is not { } fine)
            return (record, stated, trace.WithGeometryNotes([], stated));

        var retry = new StepImportTrace(initialBudget);
        try
        {
            var finerReader = new StepGeometryReader(_exchange, Context with { DistanceUncertaintyMillimeters = fine }, _protectedEdgeEnds)
            {
                FinerReadStatedTolerance = stated,
            };
            var refined = read(finerReader, retry);
            if (GetFinerReadBlockingTolerance(refined, shortest) is { } widest)
                return (record, stated, trace.WithGeometryNotes([FormattableString.Invariant(
                    $"Reading at {fine:G} mm left an edge tolerance of {widest:G} mm, at least the shortest edge length of {shortest:G} mm. The result at {stated:G} mm was retained.")], stated));
            trace = retry;
            return (refined, fine, trace.WithGeometryNotes([FormattableString.Invariant($"The file states {stated:G} mm. The body was read at {fine:G} mm to resolve its short edges.")], fine));
        }
        catch (Exception exception) when (IsImportFailure(exception))
        {
            return (record, stated, trace.WithGeometryNotes([FormattableString.Invariant($"Reading at {fine:G} mm failed ({exception.Message}). The result at {stated:G} mm was retained.")], stated));
        }
    }

    private BrepRecord ReadWithSliverRepair(Func<StepGeometryReader, StepImportTrace, BrepRecord> read, ref StepImportTrace trace)
    {
        var initialBudget = trace.Remaining;
        try
        {
            return read(this, trace);
        }
        catch (Exception failure) when (IsImportFailure(failure))
        {
            if (RetrySliverRepair(read, trace, failure, initialBudget) is not { } repaired)
                throw;
            trace = repaired.Trace;
            return repaired.Record;
        }
    }

    private (BrepRecord Record, StepImportTrace Trace)? RetrySliverRepair(
        Func<StepGeometryReader, StepImportTrace, BrepRecord> read, StepImportTrace trace, Exception failure, int initialBudget)
    {
        var repairs = new List<StepSliverRequest>();
        for (var attempt = 0; attempt < MaximumSliverRepairAttempts; attempt++)
        {
            var source = trace.FailedFace ?? (failure as StepGeometryException)?.EntityId;
            if (source is not { } id || repairs.Any(repair => repair.EntityId == id) ||
                !_exchange.Entities.TryGetValue(id, out var entity))
                return null;
            // Sliver collapse runs after mapping each authored edge, including the LINE refusal.
            if (entity.Name is not ("ADVANCED_FACE" or "FACE_SURFACE" or "FACE"))
                return null;
            repairs.Add(new(id, trace.FaceWithoutPlanarArea == id));
            trace = new(initialBudget) { SliverRepairs = [.. repairs] };
            try
            {
                var record = read(this, trace);
                return trace.RemovedSlivers.Count == repairs.Count ? (record, trace) : null;
            }
            catch (Exception error) when (IsImportFailure(error))
            {
                // A fresh attempt can discover another refused face. If the accumulated
                // repairs fail, the caller retains the diagnostic from the original read.
                failure = error;
            }
        }
        return null;
    }

    private BrepRecord ReadImportBody(StepImportItem item, StepImportTrace trace)
    {
        if (item.ShellId is { } shellId)
            return AssembleShells(item.EntityId, [ReadShellDefinition(shellId)], solid: false, trace);
        if (_exchange.Entities[item.SourceId].Name == "SHELL_BASED_SURFACE_MODEL")
            return AssembleShells(item.EntityId, ReadSurfaceModelDefinitions(item.SourceId), solid: false, trace);
        return ReadAssembledSolid(item.EntityId, ReadSolidDefinitions(item.EntityId), trace);
    }

    private static IEnumerable<StepImportItem> ReadImportItems(StepExchange exchange, StepEntity source)
    {
        if (source.Name != "SHELL_BASED_SURFACE_MODEL" || source.Parameters.ElementAtOrDefault(1) is not List shellList)
        {
            yield return new(source.Id, source.Id, null);
            yield break;
        }
        var closed = new List<ulong>();
        var open = new List<ulong>();
        foreach (var reference in shellList.Items.OfType<Reference>())
        {
            var isClosed = exchange.Entities.TryGetValue(reference.Id, out var shell) &&
                shell.Name is "CLOSED_SHELL" or "ORIENTED_CLOSED_SHELL";
            (isClosed ? closed : open).Add(reference.Id);
        }
        if (closed.Count == 0 || open.Count == 0)
        {
            yield return new(source.Id, source.Id, null);
            yield break;
        }
        foreach (var id in closed)
            yield return new(id, source.Id, id);
        foreach (var id in open)
            yield return new(open.Count == 1 ? source.Id : id, source.Id, id);
    }

    private static double? FindFinerTolerance(BrepRecord record, double stated, out double shortest)
    {
        shortest = double.PositiveInfinity;
        foreach (var edge in record.Edges)
        {
            if (edge.StartVertex is not { } start || edge.EndVertex is not { } end || start == end)
                continue;
            var a = record.Vertices[start].Point;
            var b = record.Vertices[end].Point;
            var size = double.Hypot(double.Hypot(a.X - b.X, a.Y - b.Y), a.Z - b.Z);
            if (size > 0)
                shortest = Math.Min(shortest, size);
        }
        // Each endpoint carries the stated tolerance. Keep an edge at twice the tolerance
        // in the original read when its length rounds just below that boundary.
        if (shortest >= 2 * stated * (1 - 1e-9))
            return null;
        var fine = Math.Max(MinimumImportTolerance, .25 * shortest);
        return fine < stated ? fine : null;
    }

    internal static double? GetFinerReadBlockingTolerance(BrepRecord refined, double originalShortestEdge)
    {
        var widest = 0d;
        foreach (var edge in refined.Edges)
            widest = Math.Max(widest, edge.Tolerance);
        return widest < originalShortestEdge ? null : widest;
    }

    private static bool IsImportFailure(Exception exception) =>
        exception is FormatException or NotSupportedException or ArgumentException or ArithmeticException;

    private static string TextAt(StepEntity entity, int slot) =>
        (entity.Parameters.ElementAtOrDefault(slot) as Text)?.Value ?? "";

    private readonly record struct StepImportItem(ulong EntityId, ulong SourceId, ulong? ShellId);
    private readonly record struct StepSliverRequest(ulong EntityId, bool CanCollapseZeroAreaFace);

    private sealed class StepImportTrace(int remaining)
    {
        internal int Remaining { get; private set; } = remaining;
        internal bool WasReadAsSheets { get; set; }
        internal bool RecoveredExteriorVoidFacets { get; set; }
        internal ulong? FailedFace { get; set; }
        internal ulong? FaceWithoutPlanarArea { get; set; }
        internal ImmutableArray<StepSliverRequest> SliverRepairs { get; init; } = [];
        internal List<ulong> RemovedSlivers { get; } = [];
        internal ImmutableArray<ulong>.Builder FaceOrigins { get; } = ImmutableArray.CreateBuilder<ulong>();
        internal int FoldedWallCount { get; set; }
        internal int RebuiltWallCount { get; set; }
        internal double HighestRebuiltWall { get; set; }
        internal int JoinedLoopCount { get; set; }
        internal int TurnedFaceCount { get; set; }
        internal int ContinuedPatchCount { get; set; }
        internal bool RepairedShellParity { get; set; }
        internal bool TurnedSolid { get; set; }
        internal int CertifiedShellSigns { get; set; }
        internal int OffSurfaceEdgeCount { get; set; }
        internal double LargestEdgeAllowance { get; set; }
        private (ulong Face, Coordinate3 Witness)? _firstUnjoined;
        private int _facesWithUnjoinedLoops;

        internal void NoteUnjoinedLoops(ulong face, Coordinate3 witness)
        {
            _firstUnjoined ??= (face, witness);
            _facesWithUnjoinedLoops++;
        }

        private static decimal WorkingTolerance(double tolerance) =>
            decimal.Parse(tolerance.ToString("R", CultureInfo.InvariantCulture), NumberStyles.Float, CultureInfo.InvariantCulture);

        internal ImmutableArray<string> WithGeometryNotes(ImmutableArray<string> notes, double tolerance)
        {
            if (RecoveredExteriorVoidFacets)
                notes = notes.Add("doubled void shells outside the outer shell are kept as open surfaces");
            if (FoldedWallCount > 0)
            {
                var note = FormattableString.Invariant($"{FoldedWallCount} walls no wider than {WorkingTolerance(tolerance)} mm left out (an outline running out and back along itself)");
                notes = notes.Insert(RemovedSlivers.Count == 0 ? 0 : notes.Length, note);
            }
            if (RebuiltWallCount > 0)
                notes = notes.Add(FormattableString.Invariant(
                    $"{RebuiltWallCount} walls of steps up to {HighestRebuiltWall:F3} mm deep built again (the file bounds each step's floor by the edges of the face above it)"));
            if (ContinuedPatchCount > 0)
                notes = notes.Add(FormattableString.Invariant(
                    $"{ContinuedPatchCount} spline patches continued past their knot range to their faces' trims"));
            // solidcore-step/src/assembly.rs::finish_as_given. The count and maximum
            // belong to the accepted body, after every incident face has been read.
            if (OffSurfaceEdgeCount > 0)
                notes = notes.Add(FormattableString.Invariant(
                    $"{OffSurfaceEdgeCount} edges lie off their faces' surfaces by more than {WorkingTolerance(tolerance)} mm: their tolerances are the gaps they have (up to {LargestEdgeAllowance:0.000e-0} mm)"));
            if (JoinedLoopCount > 0)
                notes = notes.Add(FormattableString.Invariant($"{JoinedLoopCount} touching loops joined their neighboring face bounds."));
            if (_firstUnjoined is { } first)
            {
                var point = first.Witness;
                var more = _facesWithUnjoinedLoops - 1;
                var suffix = more > 0 ? FormattableString.Invariant($" {more} additional faces retain touching loops.") : "";
                notes = notes.Add(FormattableString.Invariant($"face #{first.Face}: its loops touch at ({point.X:R}, {point.Y:R}, {point.Z:R}) mm and were left as written.{suffix}"));
            }
            if (TurnedFaceCount > 0)
                notes = notes.Add(FormattableString.Invariant(
                    $"{TurnedFaceCount} faces turned over: their loops disagree with their same_sense"));
            if (TurnedSolid)
                notes = notes.Add("solid turned outward: its shells faced inward");
            return notes;
        }

        internal void CountFace(ulong id, int bodyFaceCount)
        {
            if (Remaining == 0)
                throw new StepGeometryException(id, $"The exchange exceeds {MaximumFacesPerImport} faces.");
            Remaining--;
            if (bodyFaceCount >= MaximumFacesPerImportedBody)
                throw new StepGeometryException(id, $"The body exceeds {MaximumFacesPerImportedBody} faces.");
        }
    }
}
