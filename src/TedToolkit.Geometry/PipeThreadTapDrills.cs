// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts ISO 2306 tables 5 and 6 and the pipe cases of solidcore/src/threads/catalogue.rs.

namespace TedToolkit.Geometry;

/// <summary>A selected tap drill for a pipe or hose thread, in millimetres.</summary>
/// <param name="DiameterMillimetres">The preferred drill diameter.</param>
/// <param name="Iso2306Table">The ISO 2306 table number when a listed drill supplies the diameter.</param>
/// <param name="IsMarkedOutsideIsoR235">Whether ISO 2306 marks the drill as absent from ISO/R 235.</param>
public readonly record struct PipeTapDrill(double DiameterMillimetres, byte? Iso2306Table = null, bool IsMarkedOutsideIsoR235 = false);

/// <summary>The range of tap-drill diameters in millimetres.</summary>
/// <param name="MinimumMillimetres">The smallest included diameter.</param>
/// <param name="MaximumMillimetres">The largest included diameter.</param>
public readonly record struct PipeTapDrillRange(double MinimumMillimetres, double MaximumMillimetres);

/// <summary>Gets ISO 2306 pipe drills and the catalogue's basic or fitted drill ranges.</summary>
public static class PipeThreadTapDrills
{
    private static readonly Dictionary<uint, int> GasDrills = new()
    {
        [2] = 880, [4] = 1180, [6] = 1525, [8] = 1900, [10] = 2100, [12] = 2450,
        [14] = 2825, [16] = 3075, [20] = 3950, [24] = 4500, [28] = 5100, [32] = 5700,
    };

    private static readonly Dictionary<uint, int> RpDrills = new()
    {
        [2] = 860, [4] = 1150, [6] = 1500, [8] = 1850, [12] = 2400, [16] = 3025, [20] = 3900, [24] = 4500, [32] = 5650,
    };

    /// <summary>Gets the ISO 2306 drill when listed. External R uses the drill of the matching Rp size.</summary>
    public static bool TryGetIso2306(IsoPipeThreadSize size, out PipeTapDrill drill)
    {
        var nominal = size.NominalSize.Sixteenths;
        if (size.Series == IsoPipeThreadSeries.G && GasDrills.TryGetValue(nominal, out var gas))
        {
            drill = new(gas / 100.0, 5);
            return true;
        }
        if (size.Series is IsoPipeThreadSeries.R or IsoPipeThreadSeries.Rp && RpDrills.TryGetValue(nominal, out var rp))
        {
            drill = new(rp / 100.0, 6, nominal == 32);
            return true;
        }
        drill = default;
        return false;
    }

    /// <summary>Gets the table drill or the rounded internal minor diameter for an ISO pipe thread.</summary>
    public static PipeTapDrill GetDefault(IsoPipeThreadSize size) => TryGetIso2306(size, out var drill) ? drill :
        GetMinorDrill(size.GetGroove(ThreadSide.Internal));

    /// <summary>Gets the rounded internal minor diameter for an American pipe thread published by the aggregate catalogue.</summary>
    public static PipeTapDrill GetDefault(AmericanPipeThreadSize size) => GetMinorDrill(size.GetGroove(ThreadSide.Internal));

    /// <summary>Gets the rounded coupling minor diameter for an NPSH thread published by the aggregate catalogue.</summary>
    public static PipeTapDrill GetDefault(HoseThreadSize size) => GetMinorDrill(HoseThreadGeometry.GetNpshGroove(size, ThreadSide.Internal));

    /// <summary>Gets the ISO pipe thread's basic drill range or its internal class range when supplied.</summary>
    public static PipeTapDrillRange GetRange(IsoPipeThreadSize size, IsoPipeThreadClass? toleranceClass = null)
    {
        if (toleranceClass is { } selected)
        {
            if (!size.AvailableClasses.Contains(selected))
                throw new KeyNotFoundException("The ISO pipe thread does not offer this class.");
            if (selected != IsoPipeThreadClass.Internal)
                throw new ArgumentException("A drill range requires an internal class.", nameof(toleranceClass));
            if (!size.IsTapered && TryGetMinorRange(size.GetClassLimits(selected).Diameters, convertInches: false, out var fit))
                return fit;
        }
        var groove = size.GetGroove(ThreadSide.Internal);
        var drill = TryGetIso2306(size, out var table) ? table : GetMinorDrill(groove);
        return Ordered(2 * groove.CrestRadius, drill.DiameterMillimetres);
    }

    /// <summary>Gets the American pipe thread's basic drill range or its internal class range when supplied.</summary>
    public static PipeTapDrillRange GetRange(AmericanPipeThreadSize size, AmericanPipeThreadClass? toleranceClass = null)
    {
        var groove = size.GetGroove(ThreadSide.Internal);
        if (toleranceClass is { } selected)
        {
            if (!size.AvailableClasses.Contains(selected))
                throw new KeyNotFoundException("The American pipe thread does not offer this class.");
            if (selected is not (AmericanPipeThreadClass.Internal or AmericanPipeThreadClass.B2))
                throw new ArgumentException("A drill range requires an internal class.", nameof(toleranceClass));
            if (!size.IsTapered && TryGetMinorRange(size.GetClassLimits(selected).Diameters, convertInches: true, out var fit))
                return fit;
        }
        return Ordered(2 * groove.CrestRadius, GetMinorDrill(groove).DiameterMillimetres);
    }

    /// <summary>Gets the NPSH thread's basic drill range or its coupling class range when supplied.</summary>
    public static PipeTapDrillRange GetRange(HoseThreadSize size, ThreadSide? toleranceSide = null)
    {
        var groove = HoseThreadGeometry.GetNpshGroove(size, ThreadSide.Internal);
        if (toleranceSide is { } selected)
        {
            if (!size.HasHandbookLimits)
                throw new KeyNotFoundException("The hose size has no handbook class limits.");
            if (selected != ThreadSide.Internal)
                throw new ArgumentException("A drill range requires the coupling class.", nameof(toleranceSide));
            if (TryGetMinorRange(size.GetClassLimits(selected).Diameters, convertInches: true, out var fit))
                return fit;
        }
        return Ordered(2 * groove.CrestRadius, GetMinorDrill(groove).DiameterMillimetres);
    }

    private static PipeTapDrill GetMinorDrill(ThreadGroove groove)
    {
        var minorAtEntry = 2 * groove.CrestRadius - groove.TaperOnDiameter.GetValueOrDefault() * groove.ThreadLength.GetValueOrDefault();
        var diameter = Math.Round(minorAtEntry * 1000, MidpointRounding.AwayFromZero) / 1000;
        if (!double.IsFinite(diameter) || diameter <= 0)
            throw new ArgumentException("The drill diameter must be finite and positive.");
        return new(diameter);
    }

    private static PipeTapDrillRange Ordered(double first, double second) => new(Math.Min(first, second), Math.Max(first, second));

    private static bool TryGetMinorRange(ThreadSizeLimits limits, bool convertInches, out PipeTapDrillRange range)
    {
        if (convertInches && !limits.TryConvertInchesToMillimetres(out limits))
            throw new ArithmeticException("The inch limits could not be converted to millimetres.");
        if (limits.Minor is { Minimum: { } minimum, Maximum: { } maximum })
        {
            range = new(minimum, maximum);
            return true;
        }
        range = default;
        return false;
    }
}
