// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the uniform dimensions in solidcore/src/threads/catalogue.rs.

namespace TedToolkit.Geometry;

/// <summary>The basic dimensions that a thread standard supplies in one unit.</summary>
/// <param name="Unit">The unit of all lengths in the result.</param>
/// <param name="MajorDiameter">The basic major diameter, or pipe outside diameter for NPT and NPTF.</param>
/// <param name="Pitch">The axial pitch.</param>
/// <param name="ThreadsPerInch">The thread count, where the standard counts threads per inch.</param>
/// <param name="PitchDiameter">The basic pitch diameter.</param>
/// <param name="InternalMinorDiameter">The basic internal minor diameter.</param>
/// <param name="ExternalMinorDiameter">The basic external root diameter.</param>
/// <param name="InternalMajorDiameter">The basic internal major diameter where provided separately.</param>
/// <param name="ThreadHeight">The basic thread height.</param>
/// <param name="CrestClearance">The basic clearance supplied by the standard.</param>
/// <param name="ExternalRootRadii">The lower and upper root-radius limits of the external thread.</param>
/// <param name="CrestAndRootRadius">The radius of a rounded crest and root, where specified.</param>
/// <param name="PitchDiameterAtSmallEnd">The NPT or NPTF external pitch diameter at the small end, E0.</param>
/// <param name="EffectiveThreadLength">The NPT or NPTF effective thread length, L2.</param>
public readonly record struct ThreadCatalogueBasicDimensions(ThreadCatalogueUnit Unit, double MajorDiameter, double Pitch, double? ThreadsPerInch = null,
    double? PitchDiameter = null, double? InternalMinorDiameter = null, double? ExternalMinorDiameter = null, double? InternalMajorDiameter = null,
    double? ThreadHeight = null, double? CrestClearance = null, (double Minimum, double Maximum)? ExternalRootRadii = null,
    double? CrestAndRootRadius = null, double? PitchDiameterAtSmallEnd = null, double? EffectiveThreadLength = null)
{
    /// <summary>Converts lengths to millimetres while preserving a supplied threads-per-inch count.</summary>
    public ThreadCatalogueBasicDimensions ToMillimetres()
    {
        if (Unit == ThreadCatalogueUnit.Millimetre)
            return this;
        const double scale = 25.4;
        return new(ThreadCatalogueUnit.Millimetre, MajorDiameter * scale, Pitch * scale, ThreadsPerInch, PitchDiameter * scale,
            InternalMinorDiameter * scale, ExternalMinorDiameter * scale, InternalMajorDiameter * scale, ThreadHeight * scale, CrestClearance * scale,
            ExternalRootRadii is { } radii ? (radii.Minimum * scale, radii.Maximum * scale) : null, CrestAndRootRadius * scale,
            PitchDiameterAtSmallEnd * scale, EffectiveThreadLength * scale);
    }
}

public static partial class ThreadCatalogue
{
    /// <summary>Reads a thread designation and returns the basic dimensions in its standard unit.</summary>
    /// <remarks>Optional quantities are supplied when that family defines them. The pitch is the axial spacing of adjacent threads, including for multistart callouts.</remarks>
    public static bool TryGetBasicDimensions(string? designation, out ThreadCatalogueBasicDimensions dimensions)
    {
        dimensions = default;
        return TryReadDesignation(designation, out var reading) && TryGetBasicDimensions(reading.Thread, out dimensions);
    }

    private static bool TryGetBasicDimensions(ThreadCatalogueEntry entry, out ThreadCatalogueBasicDimensions dimensions)
    {
        dimensions = default;
        var item = GetItem(entry.Item);
        var scale = item.Unit == ThreadCatalogueUnit.Inch ? InchToMillimetres : 1;
        var major = entry.MajorDiameterMillimetres / scale;
        var pitch = entry.PitchMillimetres / scale;
        var count = InchToMillimetres / entry.PitchMillimetres;
        var basic = new ThreadCatalogueBasicDimensions(item.Unit, major, pitch, item.CountsThreadsPerInch ? count : null);
        switch (item.Family)
        {
            case ThreadCatalogueFamily.Metric:
                var metric = MetricThreadGeometry.GetBasicDimensions(entry.Item == ThreadCatalogueItem.Mj ? MetricThreadForm.Mj : MetricThreadForm.M, major, pitch);
                dimensions = basic with { PitchDiameter = metric.PitchDiameter, InternalMinorDiameter = metric.InternalMinorDiameter,
                    ExternalMinorDiameter = metric.ExternalMinorDiameter, ExternalRootRadii = metric.ExternalRootRadii };
                return true;
            case ThreadCatalogueFamily.Unified:
                var unified = UnifiedThreadGeometry.GetBasicDimensions(major, count);
                dimensions = basic with { PitchDiameter = unified.PitchDiameter, InternalMinorDiameter = unified.InternalMinorDiameter,
                    ExternalMinorDiameter = unified.ExternalMinorDiameter };
                return true;
            case ThreadCatalogueFamily.Unj when UnjThreadCatalogue.TryParseDesignation(entry.Designation, out var unjSize):
                var unj = unjSize.GetBasicDimensions();
                dimensions = basic with { PitchDiameter = unj.PitchDiameter, InternalMinorDiameter = unj.InternalMinorDiameter,
                    ExternalMinorDiameter = unj.ExternalMinorDiameter, ExternalRootRadii = unj.ExternalRootRadii };
                return true;
            case ThreadCatalogueFamily.Pipe:
                return TryGetPipeDimensions(entry, basic, out dimensions);
            case ThreadCatalogueFamily.Hose when HoseThreadCatalogue.TryParseDesignation(entry.Designation, out var coupling):
                var hose = coupling.GetBasicDimensions();
                dimensions = basic with { PitchDiameter = hose.Nipple.Pitch, ExternalMinorDiameter = hose.Nipple.Minor, ThreadHeight = hose.Height };
                return true;
            case ThreadCatalogueFamily.Acme:
                var acme = AcmeThreadGeometry.GetBasicDimensions(entry.Item == ThreadCatalogueItem.StubAcme ? AcmeThreadSeries.Stub : AcmeThreadSeries.GeneralPurpose, major, count);
                dimensions = basic with { PitchDiameter = acme.PitchDiameter, InternalMinorDiameter = acme.MinorDiameter,
                    ExternalMinorDiameter = acme.MinorDiameter, ThreadHeight = acme.Height };
                return true;
            case ThreadCatalogueFamily.Trapezoidal when TrapezoidalPitch.TryFromMillimetres(pitch, out var planPitch):
                var trapezoidal = TrapezoidalThreadGeometry.GetBasicDimensions(major, planPitch);
                dimensions = basic with { PitchDiameter = trapezoidal.PitchDiameter, InternalMinorDiameter = trapezoidal.InternalMinorDiameter,
                    ExternalMinorDiameter = trapezoidal.ExternalMinorDiameter, InternalMajorDiameter = trapezoidal.InternalMajorDiameter,
                    CrestClearance = trapezoidal.CrestClearance };
                return true;
            case ThreadCatalogueFamily.Buttress:
                var buttress = entry.Item == ThreadCatalogueItem.ButtressInch
                    ? ButtressThreadGeometry.GetInchBasicDimensions(major, count) : ButtressThreadGeometry.GetMetricBasicDimensions(major, pitch);
                dimensions = basic with { PitchDiameter = buttress.PitchDiameter, InternalMinorDiameter = buttress.InternalMinorDiameter,
                    ExternalMinorDiameter = buttress.ExternalMinorDiameter, InternalMajorDiameter = buttress.InternalMajorDiameter,
                    ThreadHeight = buttress.ThreadHeight };
                return true;
            case ThreadCatalogueFamily.Whitworth when WhitworthThreadCatalogue.TryParseDesignation(entry.Designation, out var legacy):
                var whitworth = legacy.GetBasicDimensions();
                dimensions = basic with { PitchDiameter = whitworth.PitchDiameter, InternalMinorDiameter = whitworth.MinorDiameter,
                    ExternalMinorDiameter = whitworth.MinorDiameter, ThreadHeight = whitworth.Depth };
                return true;
            case ThreadCatalogueFamily.Knuckle when KnuckleThreadCatalogue.TryParseDesignation(entry.Designation, out var round):
                var knuckle = round.GetBasicDimensions();
                dimensions = basic with { PitchDiameter = knuckle.PitchDiameter, InternalMinorDiameter = knuckle.InternalMinorDiameter,
                    ExternalMinorDiameter = knuckle.ExternalMinorDiameter, InternalMajorDiameter = knuckle.InternalMajorDiameter };
                return true;
            case ThreadCatalogueFamily.Pg when PgThreadCatalogue.TryParseDesignation(entry.Designation, out var conduit):
                var pg = conduit.GetBasicDimensions();
                dimensions = basic with { PitchDiameter = pg.PitchDiameter, InternalMinorDiameter = pg.MinorDiameter, ExternalMinorDiameter = pg.MinorDiameter,
                    ThreadHeight = pg.ThreadDepth, CrestAndRootRadius = pg.CrestAndRootRadius };
                return true;
            case ThreadCatalogueFamily.Sti when StiThreadCatalogue.TryParseDesignation(entry.Designation, out var insert):
                var sti = insert.GetBasicDimensions();
                dimensions = basic with { PitchDiameter = sti.PitchDiameter, InternalMinorDiameter = sti.MinorDiameter };
                return true;
            case ThreadCatalogueFamily.Square:
                dimensions = basic;
                return true;
            case ThreadCatalogueFamily.Custom when CustomThread.TryParse(entry.Designation, out var thread, out _):
                var custom = thread.Dimensions;
                dimensions = basic with { PitchDiameter = custom.PitchDiameter, InternalMinorDiameter = custom.InternalMinorDiameter,
                    ExternalMinorDiameter = custom.ExternalRootDiameter, InternalMajorDiameter = custom.InternalRootDiameter > custom.MajorDiameter ? custom.InternalRootDiameter : null,
                    ThreadHeight = custom.ExternalThreadHeight, CrestClearance = custom.CrestClearance };
                return true;
            default:
                return false;
        }
    }

    private static bool TryGetPipeDimensions(ThreadCatalogueEntry entry, ThreadCatalogueBasicDimensions basic, out ThreadCatalogueBasicDimensions dimensions)
    {
        if (IsoPipeThreadCatalogue.TryParseDesignation(entry.Designation, out var isoSize))
        {
            var iso = isoSize.GetBasicDimensions();
            dimensions = basic with { PitchDiameter = iso.PitchDiameter, InternalMinorDiameter = iso.MinorDiameter,
                ExternalMinorDiameter = iso.MinorDiameter, ThreadHeight = iso.Height };
            return true;
        }
        if (AmericanPipeThreadCatalogue.TryParseDesignation(entry.Designation, out var americanSize))
        {
            if (entry.Item is ThreadCatalogueItem.Npsm or ThreadCatalogueItem.Npsl)
            {
                var toleranceClass = entry.Item == ThreadCatalogueItem.Npsm ? AmericanPipeThreadClass.A2 : AmericanPipeThreadClass.External;
                dimensions = basic with { PitchDiameter = americanSize.GetClassLimits(toleranceClass).Diameters.Pitch.Maximum };
                return true;
            }
            var american = americanSize.GetBasicDimensions();
            dimensions = basic with { ThreadHeight = american.ThreadHeight, PitchDiameterAtSmallEnd = american.PitchDiameterAtSmallEnd,
                EffectiveThreadLength = american.EffectiveThreadLength };
            return true;
        }
        dimensions = default;
        return false;
    }
}
