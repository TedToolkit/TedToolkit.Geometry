// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the common catalogue profile and class placement from solidcore/src/threads/catalogue.rs.

namespace TedToolkit.Geometry;

public static partial class ThreadCatalogue
{
    /// <summary>Gets the cutting groove of the designated thread in millimetres and radians.</summary>
    /// <param name="designation">The thread designation.</param>
    /// <param name="side">The side whose groove is cut.</param>
    /// <param name="groove">The basic or class-modelled thread groove.</param>
    /// <param name="toleranceClass">The optional class used to place the groove between limits of size.</param>
    public static bool TryGetGroove(string? designation, ThreadSide side, out ThreadGroove groove, ThreadCatalogueClass? toleranceClass = null)
    {
        groove = default;
        if (side is not (ThreadSide.External or ThreadSide.Internal) || (toleranceClass is { } selected && selected.Side != side) ||
            !TryReadDesignation(designation, out var reading) || !TryGetBasicDimensions(reading.Thread, out var dimensions))
            return false;

        var thread = reading.Thread;
        try
        {
            if (!TryGetBasicGroove(thread, dimensions.ToMillimetres(), side, out var basic, out var pitchDiameter))
                return false;
            if (toleranceClass is not { } tolerance)
            {
                groove = basic;
                return true;
            }
            if (!TryGetClassLimits(designation, tolerance, out var limits))
                return false;
            var other = side == ThreadSide.External ? ThreadSide.Internal : ThreadSide.External;
            if (!TryGetBasicGroove(thread, dimensions.ToMillimetres(), other, out var mate, out _))
                return false;

            var externalCrest = side == ThreadSide.External ? basic.CrestRadius : mate.CrestRadius;
            var internalCrest = side == ThreadSide.Internal ? basic.CrestRadius : mate.CrestRadius;
            var scale = limits.Unit == ThreadCatalogueUnit.Inch ? InchToMillimetres : 1;
            return basic.TryPlaceParallel(limits.Limits, pitchDiameter, 2 * externalCrest, 2 * internalCrest, scale, out groove);
        }
        catch (Exception error) when (error is ArgumentException or InvalidOperationException or ArithmeticException or KeyNotFoundException)
        {
            return false;
        }
    }

    /// <summary>Gets the diameter in millimetres of the face on which the thread groove's crest lies.</summary>
    public static bool TryGetModelledCrestDiameter(string? designation, ThreadSide side, out double diameterMillimetres, ThreadCatalogueClass? toleranceClass = null)
    {
        diameterMillimetres = default;
        if (!TryGetGroove(designation, side, out var groove, toleranceClass))
            return false;
        diameterMillimetres = 2 * groove.CrestRadius;
        return true;
    }

    private static bool TryGetBasicGroove(ThreadCatalogueEntry thread, ThreadCatalogueBasicDimensions dimensions, ThreadSide side,
        out ThreadGroove groove, out double pitchDiameter)
    {
        groove = default;
        pitchDiameter = default;
        var item = GetItem(thread.Item);
        var designation = thread.Designation;
        switch (item.Family)
        {
            case ThreadCatalogueFamily.Knuckle:
                return false;
            case ThreadCatalogueFamily.Pipe when IsoPipeThreadCatalogue.TryParseDesignation(designation, out var iso):
                groove = iso.GetGroove(side);
                pitchDiameter = iso.GetBasicDimensions().PitchDiameter;
                return true;
            case ThreadCatalogueFamily.Pipe when AmericanPipeThreadCatalogue.TryParseDesignation(designation, out var american):
                groove = american.GetGroove(side);
                pitchDiameter = american.GetBasicDimensions().PitchDiameterAtGauge * InchToMillimetres;
                return true;
            case ThreadCatalogueFamily.Hose when HoseThreadCatalogue.TryParseDesignation(designation, out var hose):
                var coupling = hose.GetBasicDimensions();
                var sidePitch = side == ThreadSide.Internal && coupling.Coupling is { } inside ? inside.Pitch : coupling.Nipple.Pitch;
                groove = HoseThreadGeometry.GetNpshGroove(hose, side);
                pitchDiameter = sidePitch * InchToMillimetres;
                return true;
            case ThreadCatalogueFamily.Square when SquareThreadCatalogue.TryParseDesignation(designation, out var square):
                groove = square.GetGroove(side);
                pitchDiameter = square.DiameterMillimetres - square.UsualDepth;
                return true;
            case ThreadCatalogueFamily.Custom when CustomThread.TryParse(designation, out var custom, out _):
                pitchDiameter = custom.Dimensions.PitchDiameter;
                return custom.TryGetGroove(side, out groove, out _);
        }
        if (item.Form.Profile == ThreadCatalogueProfile.V)
        {
            // ISO 68-1 cutters use the exact profile height. The published diameter factors are rounded.
            var controlledRoot = thread.Item is ThreadCatalogueItem.Mj or ThreadCatalogueItem.Unj;
            return ThreadGroove.TryCreateSixtyDegree(side, dimensions.MajorDiameter, dimensions.Pitch, controlledRoot,
                out groove, out pitchDiameter, out _);
        }
        if (dimensions.PitchDiameter is not { } pitch || dimensions.InternalMinorDiameter is not { } minor || item.Form.Flanks is not { } flanks)
            return false;

        var major = dimensions.MajorDiameter;
        var (externalRoot, internalRoot) = (minor, major);
        if (item.Family == ThreadCatalogueFamily.Acme)
        {
            var count = AcmeThreadCatalogue.TryParseDesignation(designation, out var acme) ? acme.ThreadsPerInch : dimensions.ThreadsPerInch!.Value;
            var clearance = AcmeThreadGeometry.GetCrestClearance(count) * InchToMillimetres;
            (externalRoot, internalRoot) = (minor - clearance, major + clearance);
        }
        else if (item.Family is ThreadCatalogueFamily.Buttress or ThreadCatalogueFamily.Trapezoidal)
        {
            if (dimensions.ExternalMinorDiameter is not { } root)
                return false;
            (externalRoot, internalRoot) = (root, dimensions.InternalMajorDiameter ?? major);
        }

        pitchDiameter = pitch;
        var first = double.DegreesToRadians(flanks.FirstDegrees);
        var second = double.DegreesToRadians(flanks.SecondDegrees);
        var engagementDepth = (major - minor) / 2;
        return side == ThreadSide.External
            ? ThreadGroove.TryCreateParallel(side, first, second, major, pitch, externalRoot, engagementDepth, dimensions.Pitch, out groove)
            : ThreadGroove.TryCreateParallel(side, second, first, minor, pitch, internalRoot, engagementDepth, dimensions.Pitch, out groove);
    }
}
