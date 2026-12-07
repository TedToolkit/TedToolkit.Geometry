// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the geometric validation property checks in SolidCore's solidcore-step/src/validation.rs.

using System.Collections.Immutable;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Convert.Step;

/// <summary>Why an authored geometric quantity did not validate against the imported local geometry.</summary>
public enum StepGeometricValidationStatus
{
    /// <summary>The measured quantity exceeds the permitted difference from the stated value.</summary>
    Difference,
    /// <summary>One or more body items of the part did not import.</summary>
    MissingBody,
    /// <summary>One or more imported body measurements could not be resolved.</summary>
    UnmeasuredBody,
    /// <summary>A body authored as a solid imported as open geometry.</summary>
    OpenSolid,
}

/// <summary>A STEP geometric validation diagnostic in the part's own coordinates.</summary>
/// <param name="Property">The stated figure and its original property and product IDs.</param>
/// <param name="Status">Whether the measured figure differed or a required body was unavailable.</param>
/// <param name="Measured">The measured figure, when a difference was observed.</param>
public sealed record StepGeometricValidationIssue(StepGeometricValidationProperty Property,
    StepGeometricValidationStatus Status, StepGeometricQuantity? Measured = null);

public sealed partial class StepGeometryReader
{
    /// <summary>Compares a STEP file's geometric validation properties with the imported geometry of its parts.</summary>
    /// <param name="structure">The decoded product definitions and shape representations from the exchange.</param>
    /// <param name="import">The local bodies and failures from the same exchange.</param>
    /// <param name="cancellationToken">Cancels property traversal and body measurement.</param>
    /// <returns>Differences and unavailable-body diagnostics in property order.</returns>
    /// <remarks>Part figures use local coordinates in millimeters. Assembly totals are skipped. Area and volume
    /// use a relative threshold of 0.001, and centers use 0.001 of the part's characteristic size. Outer area is
    /// compared only for solids with one boundary shell each.</remarks>
    public static ImmutableArray<StepGeometricValidationIssue> CheckGeometricValidation(StepProductStructure structure,
        StepBodyImport import, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(structure);
        ArgumentNullException.ThrowIfNull(import);
        var stated = StepGeometricValidation.ReadStated(structure.Exchange, cancellationToken);
        if (stated.IsEmpty)
            return [];

        var assemblies = structure.Occurrences.Values.Select(occurrence => occurrence.ParentId).ToHashSet();
        var adjacent = ReadValidationRepresentationLinks(structure, cancellationToken);
        var shapes = import.Bodies.ToLookup(body => body.SourceEntityId);
        var failed = import.Failures.Select(failure => failure.SourceEntityId).ToHashSet();
        var diagnostics = ImmutableArray.CreateBuilder<StepGeometricValidationIssue>();
        var itemsByPart = new Dictionary<ulong, ulong[]>();
        var totals = new Dictionary<(ulong Definition, bool Sheet), ValidationTotals>();
        var measured = new Dictionary<StepImportedBody, ValidationMeasurement?>(ReferenceEqualityComparer.Instance);
        foreach (var figure in stated)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var id = figure.ProductDefinitionId;
            if (assemblies.Contains(id) || !structure.Definitions.TryGetValue(id, out var definition))
                continue;
            if (!itemsByPart.TryGetValue(id, out var items))
                itemsByPart[id] = items = ReadValidationBodyItems(structure, definition, adjacent, cancellationToken);
            var sheets = figure.Quantity is StepGeometricQuantity.SheetArea or StepGeometricQuantity.SheetCentre;
            var key = (id, sheets);
            if (!totals.TryGetValue(key, out var total))
                totals[key] = total = MeasureTotals(items, sheets);
            if (total.Status is { } issue)
                diagnostics.Add(new(figure, issue));
            else if (total.Count > 0 && CompareValidationQuantity(figure.Quantity, total) is { } quantity)
                diagnostics.Add(new(figure, StepGeometricValidationStatus.Difference, quantity));
        }
        return diagnostics.ToImmutable();

        ValidationTotals MeasureTotals(ulong[] items, bool sheets)
        {
            var sum = new ValidationTotals();
            var unmeasured = false;
            var opened = false;
            foreach (var item in items)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (failed.Contains(item) || !shapes.Contains(item))
                    return sum with { Status = StepGeometricValidationStatus.MissingBody };
                var type = structure.Exchange.Entities[item];
                var solid = type.Records.Any(r => IsValidationSolid(r.Name));
                foreach (var shape in shapes[item])
                {
                    if (!measured.TryGetValue(shape, out var measure))
                        measured[shape] = measure = MeasureValidationBody(shape.Record, cancellationToken);
                    if (measure is null)
                    {
                        unmeasured = true;
                        continue;
                    }
                    if (solid && !sheets && !measure.Closed)
                        opened = true;
                    if (solid == sheets)
                        continue;

                    sum = sum with
                    {
                        Volume = sum.Volume + measure.Volume,
                        Area = sum.Area + measure.Area,
                        VolumeMoment = sum.VolumeMoment.Add(measure.Centre.Scale(measure.Volume)),
                        AreaMoment = sum.AreaMoment.Add(measure.Centre.Scale(measure.Area)),
                        HasCavities = sum.HasCavities || measure.Shells > 1,
                        Count = sum.Count + 1,
                    };
                }
            }

            if (unmeasured || !double.IsFinite(sum.Volume) || !double.IsFinite(sum.Area) ||
                !sum.VolumeMoment.IsFinite || !sum.AreaMoment.IsFinite)
                return sum with { Status = StepGeometricValidationStatus.UnmeasuredBody };
            return opened ? sum with { Status = StepGeometricValidationStatus.OpenSolid } : sum;
        }
    }

    private sealed record ValidationMeasurement(double Volume, double Area, Vector3d Centre, int Shells, bool Closed);

    private readonly record struct ValidationTotals(double Volume = 0, double Area = 0, Vector3d VolumeMoment = default,
        Vector3d AreaMoment = default, bool HasCavities = false, int Count = 0, StepGeometricValidationStatus? Status = null);

    private static Dictionary<ulong, List<ulong>> ReadValidationRepresentationLinks(StepProductStructure structure,
        CancellationToken cancellationToken)
    {
        var adjacent = new Dictionary<ulong, List<ulong>>();
        foreach (var link in structure.Relationships.Values)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (link.Placement is not null)
                continue;
            if (!adjacent.TryGetValue(link.FirstRepresentationId, out var forwards))
                adjacent[link.FirstRepresentationId] = forwards = [];
            if (!adjacent.TryGetValue(link.SecondRepresentationId, out var backwards))
                adjacent[link.SecondRepresentationId] = backwards = [];
            forwards.Add(link.SecondRepresentationId);
            backwards.Add(link.FirstRepresentationId);
        }
        return adjacent;
    }

    private static ulong[] ReadValidationBodyItems(StepProductStructure structure, StepProductDefinition definition,
        Dictionary<ulong, List<ulong>> adjacent, CancellationToken cancellationToken)
    {
        var items = new HashSet<ulong>();
        var order = new List<ulong>();
        var seen = new HashSet<ulong>();
        var pending = new Queue<ulong>(definition.Shapes);
        while (pending.TryDequeue(out var id))
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!seen.Add(id) || !structure.Representations.TryGetValue(id, out var representation))
                continue;
            foreach (var item in representation.Items)
                if (structure.Exchange.Entities.TryGetValue(item, out var entity) && entity.Records.Any(record =>
                    IsValidationSolid(record.Name) || record.Name is "SHELL_BASED_SURFACE_MODEL" or "TESSELLATED_SHELL") &&
                    items.Add(item))
                    order.Add(item);
            if (adjacent.TryGetValue(id, out var partners))
                foreach (var partner in partners)
                    pending.Enqueue(partner);
        }
        return order.ToArray();
    }

    private static bool IsValidationSolid(string name) =>
        name is "MANIFOLD_SOLID_BREP" or "BREP_WITH_VOIDS" or "FACETED_BREP" or "TESSELLATED_SOLID";

    private static ValidationMeasurement? MeasureValidationBody(BrepRecord record, CancellationToken cancellationToken)
    {
        try
        {
            var body = BrepConverter.ToKernel(record);
            var shells = record.GetMaterialRegionIndices().Sum(index => record.Regions[index].Shells.Length);
            if (body.IsManifoldSolid && body.TryGetMassProperties(1, default, out var mass))
                return new(mass.Volume, mass.SurfaceArea, new(mass.Centroid.X, mass.Centroid.Y, mass.Centroid.Z), shells, true);

            var area = 0d;
            Vector3d moment = default;
            for (var i = 0; i < body.Faces.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (!body.TryGetFaceAreaCentroid(new(i), out var face))
                    continue;
                var centre = new Vector3d(face.Centroid.X, face.Centroid.Y, face.Centroid.Z);
                moment = moment.Add(centre.Scale(face.Area));
                area += face.Area;
            }
            return area > 0 && double.IsFinite(area) && !body.IsManifoldSolid
                ? new(0, area, moment.Scale(1 / area), shells, false) : null;
        }
        catch (Exception error) when (error is ArithmeticException or NotSupportedException or ArgumentException)
        {
            return null;
        }
    }

    private static StepGeometricQuantity? CompareValidationQuantity(StepGeometricQuantity stated, ValidationTotals totals)
    {
        const double relative = .001;
        return stated switch
        {
            StepGeometricQuantity.Volume volume when Different(volume.Value, totals.Volume) => new StepGeometricQuantity.Volume(totals.Volume),
            StepGeometricQuantity.Area area when Different(area.Value, totals.Area) => new StepGeometricQuantity.Area(totals.Area),
            StepGeometricQuantity.WettedArea area when !totals.HasCavities && Different(area.Value, totals.Area) =>
                new StepGeometricQuantity.WettedArea(totals.Area),
            StepGeometricQuantity.SheetArea area when Different(area.Value, totals.Area) => new StepGeometricQuantity.SheetArea(totals.Area),
            StepGeometricQuantity.Centre centre when totals.Volume > 0 &&
                CentreDifference(centre.Value, totals.VolumeMoment.Scale(1 / totals.Volume), Math.Cbrt(totals.Volume)) is { } solidCentre =>
                new StepGeometricQuantity.Centre(solidCentre),
            StepGeometricQuantity.SheetCentre centre when totals.Area > 0 &&
                CentreDifference(centre.Value, totals.AreaMoment.Scale(1 / totals.Area), Math.Sqrt(totals.Area)) is { } sheetCentre =>
                new StepGeometricQuantity.SheetCentre(sheetCentre),
            _ => null,
        };

        static bool Different(double authored, double measured) => Math.Abs(authored - measured) > relative * Math.Abs(authored);

        static Coordinate3? CentreDifference(Coordinate3 authored, Vector3d measured, double size)
        {
            var delta = measured.Subtract(new Vector3d(authored.X, authored.Y, authored.Z));
            return delta.Length > relative * size ? new(measured.X, measured.Y, measured.Z) : null;
        }
    }
}
