// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the cutting geometry in solidcore-ops/src/threads.rs.

using System.Diagnostics.CodeAnalysis;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

/// <summary>Builds and measures portable grooves for a thread-cutting sweep.</summary>
public static class ThreadGrooveOperations
{
    /// <summary>Reads a custom designation and constructs the external or internal groove.</summary>
    /// <returns>True when a groove can be cut. The refusal describes an invalid designation or basic groove.</returns>
    public static bool TryGetCustomGroove(string? designation, ThreadSideRecord side, out ThreadGrooveRecord groove,
        [NotNullWhen(false)] out ThreadGrooveRefusalRecord? refusal)
    {
        groove = default;
        if (!CustomThread.TryParse(designation, out var thread, out var error)
            || !thread.TryGetGroove(ThreadGrooveConverter.ToKernel(side), out var kernel, out error))
        {
            refusal = ThreadGrooveConverter.ToRecord(error);
            return false;
        }
        groove = ThreadGrooveConverter.ToRecord(kernel);
        refusal = null;
        return true;
    }

    /// <summary>Creates a portable M or MJ groove for the requested side and optional canonical class name.</summary>
    /// <returns>True when the groove is available. The refusal identifies an unavailable class or an invalid geometry request.</returns>
    public static bool TryGetMetricGroove(MetricThreadGrooveRequestRecord request, out ThreadGrooveRecord groove,
        [NotNullWhen(false)] out ThreadGrooveRefusalRecord? refusal)
    {
        groove = default;
        MetricThreadToleranceClass? toleranceClass = null;
        if (request.ToleranceClass is { } name)
        {
            if (!MetricThreadToleranceClass.TryParse(name.AsSpan(), out var parsed) || name != parsed.ToString())
            {
                refusal = new(ThreadGrooveRefusalKindRecord.ClassNotOffered, nameof(request.ToleranceClass), Detail: name);
                return false;
            }
            toleranceClass = parsed;
        }

        try
        {
            var kernel = MetricThreadGeometry.GetGroove(ThreadGrooveConverter.ToKernel(request.Form), request.MajorDiameter,
                request.Pitch, ThreadGrooveConverter.ToKernel(request.Side), toleranceClass);
            groove = ThreadGrooveConverter.ToRecord(kernel);
            refusal = null;
            return true;
        }
        catch (Exception error) when (error is ArgumentException or KeyNotFoundException or InvalidOperationException or ArithmeticException)
        {
            refusal = ReportGrooveRefusal(error, nameof(request.ToleranceClass));
        }
        return false;
    }

    /// <summary>Creates a portable Unified groove for the requested inch dimensions, side, and optional canonical tolerance class.</summary>
    /// <returns>True when a groove is available. On failure, the refusal identifies an unavailable series or class, or invalid dimensions.</returns>
    public static bool TryGetUnifiedGroove(UnifiedThreadGrooveRequestRecord request, out ThreadGrooveRecord groove,
        [NotNullWhen(false)] out ThreadGrooveRefusalRecord? refusal)
    {
        groove = default;
        if (!UnifiedThreadCatalogue.TryParseSeries(request.Series, out var series))
        {
            refusal = new(ThreadGrooveRefusalKindRecord.NotFound, nameof(request.Series), Detail: request.Series);
            return false;
        }

        UnifiedThreadClass? toleranceClass = null;
        if (request.ToleranceClass is { } name)
        {
            if (!UnifiedThreadClasses.TryParse(name, out var parsed) || name != UnifiedThreadClasses.GetName(parsed))
            {
                refusal = new(ThreadGrooveRefusalKindRecord.ClassNotOffered, nameof(request.ToleranceClass), Detail: name);
                return false;
            }
            toleranceClass = parsed;
        }

        try
        {
            var kernel = UnifiedThreadGeometry.GetGroove(request.MajorDiameterInches, request.ThreadsPerInch, series,
                ThreadGrooveConverter.ToKernel(request.Side), toleranceClass);
            groove = ThreadGrooveConverter.ToRecord(kernel);
            refusal = null;
            return true;
        }
        catch (Exception error) when (error is ArgumentException or KeyNotFoundException or InvalidOperationException or ArithmeticException)
        {
            refusal = ReportGrooveRefusal(error, nameof(request.ToleranceClass));
        }
        return false;
    }

    /// <summary>Creates a portable UNJ cutting groove for a specified series, inch diameter and threads per inch.</summary>
    /// <returns>True when the listed size and class can be modelled. A refusal identifies an unavailable size or class, or invalid geometry.</returns>
    public static bool TryGetUnjGroove(UnjThreadGrooveRequestRecord request, out ThreadGrooveRecord groove,
        [NotNullWhen(false)] out ThreadGrooveRefusalRecord? refusal)
    {
        groove = default;
        if (!UnjThreadCatalogue.TryParseSeries(request.Series, out var series) ||
            !UnjThreadCatalogue.TryFind(series, request.MajorDiameterInches, request.ThreadsPerInch, out var size))
        {
            refusal = new(ThreadGrooveRefusalKindRecord.NotFound, Detail: "The UNJ series does not contain the requested size.");
            return false;
        }

        UnjThreadClass? toleranceClass = request.ToleranceClass switch
        {
            "3A" => UnjThreadClass.A3,
            "3B" => UnjThreadClass.B3,
            _ => null,
        };
        if (request.ToleranceClass is { } name && toleranceClass is null)
        {
            refusal = new(ThreadGrooveRefusalKindRecord.ClassNotOffered, nameof(request.ToleranceClass), Detail: name);
            return false;
        }

        try
        {
            groove = ThreadGrooveConverter.ToRecord(size.GetGroove(ThreadGrooveConverter.ToKernel(request.Side), toleranceClass));
            refusal = null;
            return true;
        }
        catch (Exception error) when (error is ArgumentException or KeyNotFoundException or InvalidOperationException or ArithmeticException)
        {
            refusal = ReportGrooveRefusal(error, nameof(request.ToleranceClass));
        }
        return false;
    }

    /// <summary>Creates a portable cutting groove for a listed screw-thread insert size.</summary>
    /// <returns>True when the designation and requested class can be modelled. A refusal describes which input or geometry is unavailable.</returns>
    public static bool TryGetStiGroove(StiThreadGrooveRequestRecord request, out ThreadGrooveRecord groove,
        [NotNullWhen(false)] out ThreadGrooveRefusalRecord? refusal)
    {
        groove = default;
        if (!StiThreadCatalogue.TryParseDesignation(request.Designation, out var size))
        {
            refusal = new(ThreadGrooveRefusalKindRecord.NotFound, nameof(request.Designation), Detail: request.Designation);
            return false;
        }

        StiThreadClass? toleranceClass = request.ToleranceClass switch
        {
            "2B" => StiThreadClass.B2,
            "3B" => StiThreadClass.B3,
            _ => null,
        };
        if (request.ToleranceClass is { } name && toleranceClass is null)
        {
            refusal = new(ThreadGrooveRefusalKindRecord.ClassNotOffered, nameof(request.ToleranceClass), Detail: name);
            return false;
        }

        try
        {
            groove = ThreadGrooveConverter.ToRecord(size.GetGroove(ThreadGrooveConverter.ToKernel(request.Side), toleranceClass));
            refusal = null;
            return true;
        }
        catch (Exception error) when (error is ArgumentException or KeyNotFoundException or InvalidOperationException or ArithmeticException)
        {
            refusal = ReportGrooveRefusal(error, nameof(request.ToleranceClass));
        }
        return false;
    }

    /// <summary>Creates a portable Acme, Stub Acme or sanitary fitting groove for the specified inch dimensions.</summary>
    /// <returns>True when the side and class can be cut. A refusal identifies unavailable or invalid inputs.</returns>
    public static bool TryGetAcmeGroove(AcmeThreadGrooveRequestRecord request, out ThreadGrooveRecord groove,
        [NotNullWhen(false)] out ThreadGrooveRefusalRecord? refusal)
    {
        groove = default;
        if (!AcmeThreadCatalogue.TryParseSeries(request.Series, out var series))
        {
            refusal = new(ThreadGrooveRefusalKindRecord.NotFound, nameof(request.Series), Detail: request.Series);
            return false;
        }
        AcmeThreadClass? toleranceClass = null;
        if (request.ToleranceClass is { } name)
        {
            if (!AcmeThreadClasses.TryParse(name, out var parsed) || AcmeThreadClasses.GetName(parsed) != name)
            {
                refusal = new(ThreadGrooveRefusalKindRecord.ClassNotOffered, nameof(request.ToleranceClass), Detail: name);
                return false;
            }
            toleranceClass = parsed;
        }

        try
        {
            var kernel = AcmeThreadGeometry.GetGroove(series, request.MajorDiameterInches, request.ThreadsPerInch,
                ThreadGrooveConverter.ToKernel(request.Side), toleranceClass);
            groove = ThreadGrooveConverter.ToRecord(kernel);
            refusal = null;
            return true;
        }
        catch (Exception error) when (error is ArgumentException or KeyNotFoundException or InvalidOperationException or ArithmeticException)
        {
            refusal = ReportGrooveRefusal(error, nameof(request.ToleranceClass));
        }
        return false;
    }

    /// <summary>Creates an inch buttress groove with an optional H28 tolerance class. The cutter uses millimetres.</summary>
    /// <returns>True when the side and class form a cuttable groove. Otherwise the refusal identifies the failed input or geometry.</returns>
    public static bool TryGetInchButtressGroove(InchButtressThreadGrooveRequestRecord request, out ThreadGrooveRecord groove,
        [NotNullWhen(false)] out ThreadGrooveRefusalRecord? refusal)
    {
        groove = default;
        ButtressThreadClass? toleranceClass = null;
        if (request.ToleranceClass is { } name)
        {
            if (name is not ("1" or "2" or "3") || !ButtressThreadGeometry.TryParseClass(name, out var parsed))
            {
                refusal = new(ThreadGrooveRefusalKindRecord.ClassNotOffered, nameof(request.ToleranceClass), Detail: name);
                return false;
            }
            toleranceClass = parsed;
        }
        try
        {
            var kernel = ButtressThreadGeometry.GetInchGroove(request.MajorDiameterInches, request.ThreadsPerInch,
                ThreadGrooveConverter.ToKernel(request.Side), toleranceClass);
            groove = ThreadGrooveConverter.ToRecord(kernel);
            refusal = null;
            return true;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException)
        {
            refusal = ReportGrooveRefusal(error, nameof(request.ToleranceClass));
            return false;
        }
    }

    /// <summary>Creates a metric buttress groove in millimetres. A request for a tolerance class is refused.</summary>
    public static bool TryGetMetricButtressGroove(MetricButtressThreadGrooveRequestRecord request, out ThreadGrooveRecord groove,
        [NotNullWhen(false)] out ThreadGrooveRefusalRecord? refusal)
    {
        groove = default;
        if (request.ToleranceClass is { } name)
        {
            refusal = new(ThreadGrooveRefusalKindRecord.ClassNotOffered, nameof(request.ToleranceClass), Detail: name);
            return false;
        }
        try
        {
            var kernel = ButtressThreadGeometry.GetMetricGroove(request.MajorDiameterMillimetres, request.PitchMillimetres,
                ThreadGrooveConverter.ToKernel(request.Side));
            groove = ThreadGrooveConverter.ToRecord(kernel);
            refusal = null;
            return true;
        }
        catch (ArgumentException error)
        {
            refusal = ReportGrooveRefusal(error, nameof(request.ToleranceClass));
            return false;
        }
    }

    /// <summary>Creates a listed NPSH cutting groove in millimetres, with an optional handbook nipple or coupling fit.</summary>
    public static bool TryGetHoseGroove(HoseThreadGrooveRequestRecord request, out ThreadGrooveRecord groove,
        [NotNullWhen(false)] out ThreadGrooveRefusalRecord? refusal)
    {
        groove = default;
        if (!HoseThreadCatalogue.TryParseDesignation(request.Designation, out var size) || size.Series != HoseThreadSeries.Npsh)
        {
            refusal = new(ThreadGrooveRefusalKindRecord.NotFound, nameof(request.Designation), Detail: request.Designation);
            return false;
        }
        if (request.ToleranceClass is { } name)
        {
            if (!size.HasHandbookLimits || name is not ("nipple" or "coupling"))
            {
                refusal = new(ThreadGrooveRefusalKindRecord.ClassNotOffered, nameof(request.ToleranceClass), Detail: name);
                return false;
            }
            var classSide = name == "nipple" ? ThreadSideRecord.External : ThreadSideRecord.Internal;
            if (classSide != request.Side)
            {
                refusal = new(ThreadGrooveRefusalKindRecord.Invalid, nameof(request.ToleranceClass), Detail: "The hose class is for the other side.");
                return false;
            }
        }
        try
        {
            var side = ThreadGrooveConverter.ToKernel(request.Side);
            var kernel = HoseThreadGeometry.GetNpshGroove(size, side, request.ToleranceClass is not null);
            groove = ThreadGrooveConverter.ToRecord(kernel);
            refusal = null;
            return true;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or KeyNotFoundException)
        {
            refusal = ReportGrooveRefusal(error, nameof(request.ToleranceClass));
            return false;
        }
    }

    /// <summary>Creates a listed American pipe cutting groove in millimetres, with an optional parallel-thread fit.</summary>
    public static bool TryGetAmericanPipeGroove(AmericanPipeThreadGrooveRequestRecord request, out ThreadGrooveRecord groove,
        [NotNullWhen(false)] out ThreadGrooveRefusalRecord? refusal)
    {
        groove = default;
        if (!AmericanPipeThreadCatalogue.TryParseDesignation(request.Designation, out var size) || !size.IsInAggregateCatalogue)
        {
            refusal = new(ThreadGrooveRefusalKindRecord.NotFound, nameof(request.Designation), Detail: request.Designation);
            return false;
        }
        AmericanPipeThreadClass? toleranceClass = null;
        if (request.ToleranceClass is { } name)
        {
            if (!AmericanPipeThreadGeometry.TryParseClass(name, out var parsed) || !size.AvailableClasses.Contains(parsed))
            {
                refusal = new(ThreadGrooveRefusalKindRecord.ClassNotOffered, nameof(request.ToleranceClass), Detail: name);
                return false;
            }
            toleranceClass = parsed;
        }
        try
        {
            var side = ThreadGrooveConverter.ToKernel(request.Side);
            var kernel = toleranceClass is { } selected ? size.GetGroove(side, selected) : size.GetGroove(side);
            groove = ThreadGrooveConverter.ToRecord(kernel);
            refusal = null;
            return true;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException)
        {
            refusal = ReportGrooveRefusal(error, nameof(request.ToleranceClass));
            return false;
        }
    }

    /// <summary>Creates a listed ISO pipe cutting groove in millimetres, with an optional parallel-thread fit.</summary>
    public static bool TryGetIsoPipeGroove(IsoPipeThreadGrooveRequestRecord request, out ThreadGrooveRecord groove,
        [NotNullWhen(false)] out ThreadGrooveRefusalRecord? refusal)
    {
        groove = default;
        if (!IsoPipeThreadCatalogue.TryParseDesignation(request.Designation, out var size))
        {
            refusal = new(ThreadGrooveRefusalKindRecord.NotFound, nameof(request.Designation), Detail: request.Designation);
            return false;
        }
        IsoPipeThreadClass? toleranceClass = null;
        if (request.ToleranceClass is { } name)
        {
            if (!IsoPipeThreadGeometry.TryParseClass(name, out var parsed) || !size.AvailableClasses.Contains(parsed))
            {
                refusal = new(ThreadGrooveRefusalKindRecord.ClassNotOffered, nameof(request.ToleranceClass), Detail: name);
                return false;
            }
            toleranceClass = parsed;
        }
        try
        {
            groove = ThreadGrooveConverter.ToRecord(size.GetGroove(ThreadGrooveConverter.ToKernel(request.Side), toleranceClass));
            refusal = null;
            return true;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or KeyNotFoundException)
        {
            refusal = ReportGrooveRefusal(error, nameof(request.ToleranceClass));
            return false;
        }
    }

    /// <summary>Creates a listed BSW, BSF or BA cutting groove in millimetres, with an optional H28 fit.</summary>
    public static bool TryGetWhitworthGroove(WhitworthThreadGrooveRequestRecord request, out ThreadGrooveRecord groove,
        [NotNullWhen(false)] out ThreadGrooveRefusalRecord? refusal)
    {
        groove = default;
        if (!WhitworthThreadCatalogue.TryParseDesignation(request.Designation, out var size))
        {
            refusal = new(ThreadGrooveRefusalKindRecord.NotFound, nameof(request.Designation), Detail: request.Designation);
            return false;
        }
        WhitworthThreadFit? fit = null;
        if (request.Fit is { } requestedFit)
        {
            if (!size.IsInHandbook || !WhitworthThreadGeometry.TryParseFit(requestedFit.Name, out var parsed) ||
                requestedFit.Name != WhitworthThreadGeometry.GetFitName(parsed))
            {
                refusal = new(ThreadGrooveRefusalKindRecord.ClassNotOffered, nameof(request.Fit), Detail: requestedFit.Name);
                return false;
            }
            if (request.Side != requestedFit.Side)
            {
                refusal = new(ThreadGrooveRefusalKindRecord.Invalid, nameof(request.Fit), Detail: "The Whitworth fit is for the other thread side.");
                return false;
            }
            fit = parsed;
        }
        try
        {
            groove = ThreadGrooveConverter.ToRecord(size.GetGroove(ThreadGrooveConverter.ToKernel(request.Side), fit));
            refusal = null;
            return true;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or KeyNotFoundException)
        {
            refusal = ReportGrooveRefusal(error, nameof(request.Fit));
            return false;
        }
    }

    /// <summary>Looks up a listed Pg designation and creates its straight-flank cutting groove in millimetres.</summary>
    public static bool TryGetPgGroove(string? designation, ThreadSideRecord side, out ThreadGrooveRecord groove,
        [NotNullWhen(false)] out ThreadGrooveRefusalRecord? refusal)
    {
        groove = default;
        if (!PgThreadCatalogue.TryParseDesignation(designation, out var size))
        {
            refusal = new(ThreadGrooveRefusalKindRecord.NotFound, nameof(designation), Detail: designation);
            return false;
        }
        try
        {
            groove = ThreadGrooveConverter.ToRecord(size.GetGroove(ThreadGrooveConverter.ToKernel(side)));
            refusal = null;
            return true;
        }
        catch (Exception error) when (error is ArgumentException or InvalidOperationException)
        {
            refusal = ReportGrooveRefusal(error, nameof(side));
            return false;
        }
    }

    /// <summary>Creates the trapezoidal groove for a diameter, ISO 2902 pitch and optional ISO 2903 class.</summary>
    public static bool TryGetTrapezoidalGroove(TrapezoidalThreadGrooveRequestRecord request, out ThreadGrooveRecord groove,
        [NotNullWhen(false)] out ThreadGrooveRefusalRecord? refusal)
    {
        groove = default;
        if (!TrapezoidalPitch.TryFromMillimetres(request.PitchMillimetres, out var pitch))
        {
            refusal = new(ThreadGrooveRefusalKindRecord.NotFound, nameof(request.PitchMillimetres), Detail: "The pitch is unavailable in ISO 2902.");
            return false;
        }
        TrapezoidalThreadClass? toleranceClass = null;
        if (request.ToleranceClass is { } name)
        {
            if (!TrapezoidalThreadClasses.TryParse(name, out var parsed) || name != TrapezoidalThreadClasses.GetName(parsed))
            {
                refusal = new(ThreadGrooveRefusalKindRecord.ClassNotOffered, nameof(request.ToleranceClass), Detail: name);
                return false;
            }
            toleranceClass = parsed;
        }
        try
        {
            groove = ThreadGrooveConverter.ToRecord(TrapezoidalThreadGeometry.GetGroove(request.MajorDiameterMillimetres, pitch,
                ThreadGrooveConverter.ToKernel(request.Side), toleranceClass));
            refusal = null;
            return true;
        }
        catch (Exception error) when (error is ArgumentException or KeyNotFoundException or ArithmeticException)
        {
            refusal = ReportGrooveRefusal(error, nameof(request.ToleranceClass));
        }
        return false;
    }

    /// <summary>Creates the usual basic groove in millimetres for a listed square thread.</summary>
    public static bool TryGetSquareGroove(string? designation, ThreadSideRecord side, out ThreadGrooveRecord groove,
        [NotNullWhen(false)] out ThreadGrooveRefusalRecord? refusal)
    {
        groove = default;
        if (!SquareThreadCatalogue.TryParseDesignation(designation, out var size))
        {
            refusal = new(ThreadGrooveRefusalKindRecord.NotFound, nameof(designation), Detail: designation);
            return false;
        }
        try
        {
            groove = ThreadGrooveConverter.ToRecord(size.GetGroove(ThreadGrooveConverter.ToKernel(side)));
            refusal = null;
            return true;
        }
        catch (ArgumentOutOfRangeException error)
        {
            refusal = ReportRangeRefusal(error);
        }
        return false;
    }

    private static ThreadGrooveRefusalRecord ReportGrooveRefusal(Exception error, string classParameter) => error switch
    {
        ArgumentOutOfRangeException range => ReportRangeRefusal(range),
        ArgumentException argument => new(ThreadGrooveRefusalKindRecord.Invalid, argument.ParamName, Detail: argument.Message),
        KeyNotFoundException => new(ThreadGrooveRefusalKindRecord.ClassNotOffered, classParameter, Detail: error.Message),
        InvalidOperationException => new(ThreadGrooveRefusalKindRecord.NotFound, Detail: error.Message),
        _ => new(ThreadGrooveRefusalKindRecord.Arithmetic, Detail: error.Message),
    };

    private static ThreadGrooveRefusalRecord ReportRangeRefusal(ArgumentOutOfRangeException error) =>
        error.ActualValue is double value && !double.IsFinite(value)
            ? new(ThreadGrooveRefusalKindRecord.Nonfinite, error.ParamName)
            : new(ThreadGrooveRefusalKindRecord.OutOfRange, error.ParamName, error.ActualValue as double?, Detail: error.Message);

    /// <inheritdoc cref="ThreadGroove.GetWidth"/>
    public static double GetWidth(ThreadGrooveRecord groove, double radius) => ThreadGrooveConverter.ToKernel(groove).GetWidth(radius);

    /// <inheritdoc cref="ThreadGroove.GetExtents"/>
    public static (double Negative, double Positive) GetExtents(ThreadGrooveRecord groove, double radius) =>
        ThreadGrooveConverter.ToKernel(groove).GetExtents(radius);

    /// <inheritdoc cref="ThreadGroove.MajorRadius" path="/summary"/>
    public static double GetMajorRadius(ThreadGrooveRecord groove) => ThreadGrooveConverter.ToKernel(groove).MajorRadius;

    /// <inheritdoc cref="ThreadGroove.StartMajorDiameter" path="/summary"/>
    public static double GetStartMajorDiameter(ThreadGrooveRecord groove) => ThreadGrooveConverter.ToKernel(groove).StartMajorDiameter;

    /// <inheritdoc cref="ThreadGroove.Reach" path="/summary"/>
    public static double GetReach(ThreadGrooveRecord groove) => ThreadGrooveConverter.ToKernel(groove).Reach;

    /// <inheritdoc cref="ThreadGroove.WithMajorDiameter"/>
    public static ThreadGrooveRecord WithMajorDiameter(ThreadGrooveRecord groove, double majorDiameter) =>
        ThreadGrooveConverter.ToRecord(ThreadGrooveConverter.ToKernel(groove).WithMajorDiameter(majorDiameter));

    /// <inheritdoc cref="ThreadGroove.CreateSection" path="/summary|/remarks"/>
    public static ThreadGrooveSectionRecord CreateSection(ThreadGrooveRecord groove, double faceRadius) =>
        ThreadGrooveConverter.ToRecord(ThreadGrooveConverter.ToKernel(groove).CreateSection(faceRadius));
}
