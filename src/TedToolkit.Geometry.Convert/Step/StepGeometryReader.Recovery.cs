// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's solidcore-step/src/topology.rs selective body and face recovery.

using System.Collections.Immutable;
using System.Globalization;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Convert.Step;

/// <summary>A recovered STEP body and the source of its faces.</summary>
/// <param name="Record">The recovered boundary representation in millimeters.</param>
/// <param name="FaceOrigins">The original entity IDs in record face order.</param>
/// <param name="IsSheet">True if the body was read as sheets or has no closed shells.</param>
/// <param name="ToleranceMillimeters">The geometry fitting tolerance used for the recovered body.</param>
/// <param name="Notes">Diagnostics from topology assembly and feature-based tolerance adjustment.</param>
public sealed record StepRecoveredBody(BrepRecord Record, ImmutableArray<ulong> FaceOrigins, bool IsSheet,
    double ToleranceMillimeters, ImmutableArray<string> Notes);

/// <summary>The outcome of reading one face independently of the rest of its body.</summary>
/// <param name="FaceId">The source face, or its original shell occurrence when it failed.</param>
/// <param name="Record">The one-face B-rep on success.</param>
/// <param name="Failure">The face-specific diagnostic on failure.</param>
public sealed record StepFaceRead(ulong FaceId, BrepRecord? Record, string? Failure);

public sealed partial class StepGeometryReader
{
    /// <summary>Reads a STEP body after omitting the selected source faces or oriented face uses.</summary>
    /// <param name="id">The solid, surface model, shell, or face instance.</param>
    /// <param name="excludedFaces">IDs of faces or authored oriented face uses to skip.</param>
    /// <returns>The retained topology with shared edges and source face IDs.</returns>
    /// <remarks>An omitted face allows open shells. A complete remaining shell still bounds a region.</remarks>
    /// <exception cref="StepGeometryException">The retained faces could not be assembled or an entire shell was omitted.</exception>
    public StepRecoveredBody ReadBodyExcludingFaces(ulong id, ReadOnlySpan<ulong> excludedFaces) =>
        ReadRecoveredBody(id, new StepSheetRecovery(false, excludedFaces.ToArray().ToHashSet()));

    /// <summary>Reads a STEP body's faces as shells, accepting free boundary edges in a declared solid.</summary>
    /// <param name="id">The solid, surface model, shell, or face instance.</param>
    /// <returns>The recovered shell geometry and source face IDs.</returns>
    /// <remarks>Both uses of a shared edge retain their incidence. Closed cavity shells retain their void region.</remarks>
    /// <exception cref="StepGeometryException">The source or one of its faces could not be read.</exception>
    public StepRecoveredBody ReadBodyAsSheets(ulong id) => ReadRecoveredBody(id, new StepSheetRecovery(true, []));

    /// <summary>Reads each face of a STEP body as an independent sheet.</summary>
    /// <param name="id">The solid, surface model, shell, or face instance.</param>
    /// <returns>Results in authored shell and face order. Each failure has its own diagnostic.</returns>
    /// <remarks>The faces follow their shell-side orientations. For the original item of a mixed surface model,
    /// this reads its open shells. The closed shells can be read by their individual IDs.</remarks>
    /// <exception cref="StepGeometryException">The body does not provide a usable shell list or exceeds its face limit.</exception>
    public ImmutableArray<StepFaceRead> ReadBodyFaces(ulong id)
    {
        var reader = new StepGeometryReader(_exchange, ImportContext(Context), _protectedEdgeEnds);
        var shells = reader.ReadRecoveryShells(id, out _);
        var results = ImmutableArray.CreateBuilder<StepFaceRead>();
        var remaining = MaximumFacesPerImport;
        foreach (var shell in shells)
            foreach (var face in shell.FaceIds)
            {
                if (results.Count == MaximumFacesPerImportedBody)
                    throw new StepGeometryException(id, $"The body exceeds {MaximumFacesPerImportedBody} faces.");
                var trace = new StepImportTrace(remaining);
                try
                {
                    var record = reader.AssembleShells(id, [new(shell.Id, false, shell.IsReversed, [face])], solid: false, trace);
                    results.Add(new(trace.FaceOrigins[0], record, null));
                }
                catch (Exception exception) when (IsImportFailure(exception))
                {
                    results.Add(new(face, null, $"face #{face}: {exception.Message}"));
                }
                remaining = trace.Remaining;
            }
        return results.ToImmutable();
    }

    /// <summary>Finds the first representable face number named by a STEP import diagnostic.</summary>
    /// <param name="diagnostic">The diagnostic, with face references written as <c>face #</c> followed by digits.</param>
    /// <param name="faceId">The parsed instance ID on success.</param>
    /// <returns>True when the diagnostic contains a representable face ID.</returns>
    public static bool TryGetNamedFace(string diagnostic, out ulong faceId)
    {
        ArgumentNullException.ThrowIfNull(diagnostic);
        const string marker = "face #";
        var cursor = 0;
        while (diagnostic.IndexOf(marker, cursor, StringComparison.Ordinal) is var index && index >= 0)
        {
            var start = index + marker.Length;
            cursor = start;
            while (cursor < diagnostic.Length && char.IsAsciiDigit(diagnostic[cursor]))
                cursor++;
            if (cursor > start && ulong.TryParse(diagnostic.AsSpan(start, cursor - start), NumberStyles.None,
                    CultureInfo.InvariantCulture, out faceId))
                return true;
        }
        faceId = default;
        return false;
    }

    private StepRecoveredBody ReadRecoveredBody(ulong id, StepSheetRecovery recovery)
    {
        var reader = new StepGeometryReader(_exchange, ImportContext(Context), _protectedEdgeEnds);
        var shells = reader.ReadRecoveryShells(id, out var solid);
        var trace = new StepImportTrace(MaximumFacesPerImport);
        var (record, tolerance, notes) = reader.ReadAtFeatureTolerance((at, attempt) =>
        {
            recovery.Reset();
            var body = at.AssembleShells(id, shells, solid, attempt, recovery);
            return solid && !attempt.WasReadAsSheets
                ? OrientSolidShells(id, body, certify: attempt.RemovedSlivers.Count > 0) : body;
        }, ref trace);
        var sheet = trace.WasReadAsSheets || record.Regions.Length == 1;
        return new(record, trace.FaceOrigins.ToImmutable(), sheet, tolerance, notes);
    }

    private IReadOnlyList<StepShellDefinition> ReadRecoveryShells(ulong id, out bool solid)
    {
        var entity = RequireEntity(id);
        var kind = BodyOrder(entity.Name);
        solid = kind == 0 && entity.Name != "SHELL_BASED_SURFACE_MODEL";
        if (solid)
            return ReadSolidDefinitions(id, requireClosed: false);
        switch (kind)
        {
            case 0:
                var shells = ReadSurfaceModelDefinitions(id);
                return shells.Any(shell => shell.IsClosed) && shells.Any(shell => !shell.IsClosed)
                    ? shells.Where(shell => !shell.IsClosed).ToArray() : shells;
            case 1:
                return [ReadShellDefinition(id)];
            case 2:
                return [new(id, false, false, [id])];
            default:
                throw new NotSupportedException($"STEP instance #{id} is not body topology.");
        }
    }

    private sealed class StepSheetRecovery(bool force, HashSet<ulong> excluded)
    {
        private bool _omitted;
        internal bool ReadAsSheets => force || _omitted;

        internal bool Omit(ulong id)
        {
            if (!excluded.Contains(id))
                return false;
            _omitted = true;
            return true;
        }

        internal void Reset() => _omitted = false;
    }
}
