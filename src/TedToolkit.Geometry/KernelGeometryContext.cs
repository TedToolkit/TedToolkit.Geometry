// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts traversal mark locks and local model tolerances in solidcore/src/geom/context.rs.

namespace TedToolkit.Geometry;

/// <summary>Traversal mark bits accepted by a modeling context.</summary>
[Flags]
public enum KernelMarkType
{
    /// <summary>Select no individual mark.</summary>
    NoMark = 0,
    /// <summary>The first general mark.</summary>
    Mark = 1,
    /// <summary>The second general mark.</summary>
    Mark2 = 2,
    /// <summary>The third general mark.</summary>
    Mark3 = 4,
    /// <summary>The input/output mark.</summary>
    MarkIo = 8,
    /// <summary>The validation mark.</summary>
    MarkAssert = 16,
    /// <summary>Allow every traversal mark when claiming one.</summary>
    AllMarks = 31,
}

/// <summary>Holds one modeling session's traversal marks and local model tolerances.</summary>
public sealed partial class KernelGeometryContext
{
    /// <summary>The SolidCore sentinel requesting the system model size or ratio.</summary>
    public const double UseDefault = 9876543.21;
    private static ReadOnlySpan<KernelMarkType> MarkOrder =>
        [KernelMarkType.Mark, KernelMarkType.Mark2, KernelMarkType.Mark3, KernelMarkType.MarkIo, KernelMarkType.MarkAssert];

    private readonly ulong[] _marks = [1, 1, 1, 1, 1];
    private readonly object _markGate = new();
    private KernelMarkType _locked;

    /// <summary>Creates a context with all traversal counters at one and all of its marks unlocked.</summary>
    public KernelGeometryContext(double modelSizeEstimate = UseDefault, double largeSmallSizeRatio = UseDefault)
    {
        SetModelSizeEstimate(modelSizeEstimate);
        StoredLargeSmallSizeRatio = largeSmallSizeRatio;
    }

    /// <summary>Gets or sets whether the caller is performing a Boolean operation.</summary>
    public bool DoingBoolean { get; set; }

    /// <summary>Gets the raw local model size, including the default sentinel.</summary>
    public double StoredModelSizeEstimate { get; private set; }

    /// <summary>Gets or sets the raw local large-to-small model size ratio.</summary>
    public double StoredLargeSmallSizeRatio { get; set; }

    /// <summary>Gets the modeling zone implied by the local size.</summary>
    public double ZoneTolerance { get; private set; }

    /// <summary>Gets the local size, substituting the caller's system estimate at the sentinel.</summary>
    public double GetModelSizeEstimate(double systemModelSizeEstimate = 50) =>
        StoredModelSizeEstimate == UseDefault ? systemModelSizeEstimate : StoredModelSizeEstimate;

    /// <summary>Sets the local size and returns its resulting modeling tolerance.</summary>
    public double SetModelSizeEstimate(double size)
    {
        StoredModelSizeEstimate = size;
        // Only positive sizes use the table in geom/tol.rs. Outside that table,
        // including all negative inputs, the native formula uses log10(abs(size)).
        ZoneTolerance = size < 0
            ? Math.Pow(10, Math.Floor(Math.Log10(Math.Abs(size)) / 2)) * Brep.DefaultTolerance
            : ModelingTolerance.ZoneFromSize(size == UseDefault ? 50 : size);
        return ZoneTolerance;
    }

    /// <summary>Calculates an edge or vertex zone from its largest curve and face gaps and an optional incident zone.</summary>
    public double GetGapZoneTolerance(double curveGap, double faceGap, double? incidentZone = null,
        double systemZoneTolerance = Brep.DefaultTolerance, double gapGain = 1.1)
    {
        const double uninitializedTolerance = 1.23456e-61;
        var zone = systemZoneTolerance == uninitializedTolerance ? systemZoneTolerance : ZoneTolerance;
        var curve = gapGain * curveGap / 2;
        var face = gapGain * faceGap - zone;
        // The native max3 is left-associated and max4 compares pairs. Their comparison
        // order matters for a nonfinite measurement.
        var result = incidentZone is { } other
            ? Max(Max(zone, Resolve(other)), Max(curve, face))
            : Max(Max(zone, curve), face);
        return Resolve(result);

        double Resolve(double value) => Math.Abs(value == UseDefault ? systemZoneTolerance : value);
        static double Max(double first, double second) => first > second ? first : second;
    }

    /// <summary>Returns the existing context in a caller-owned slot or creates it with default settings.</summary>
    public static KernelGeometryContext GetOrCreate(ref KernelGeometryContext? slot)
    {
        if (Volatile.Read(ref slot) is { } existing)
            return existing;
        var created = new KernelGeometryContext();
        return Interlocked.CompareExchange(ref slot, created, null) ?? created;
    }

    /// <summary>Reads a single counter. NoMark reads one beyond the largest, and AllMarks reads the IO counter.</summary>
    public ulong GetCurrentMark(KernelMarkType type)
    {
        lock (_markGate)
            return type == KernelMarkType.NoMark ? unchecked(_marks.Max() + 1) : _marks[Slot(type)];
    }

    /// <summary>Gets whether the supplied individual mark is locked.</summary>
    public bool IsMarkLocked(KernelMarkType type)
    {
        lock (_markGate)
            return IsIndividual(type) && (_locked & type) != 0;
    }

    /// <summary>Advances and claims the first mark allowed by the mask until the lock is released.</summary>
    public KernelMarkLock ClaimMark(KernelMarkType mask = KernelMarkType.AllMarks) => new(this, mask);

    /// <summary>Runs an operation with a traversal mark and releases it when the operation returns or throws.</summary>
    public T WithMark<T>(KernelMarkType mask, Func<KernelMarkType, T> operation, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(operation);
        cancellationToken.ThrowIfCancellationRequested();
        using var claimed = ClaimMark(mask);
        return operation(claimed.FirstMark);
    }

    internal KernelMarkType Acquire(KernelMarkType mask, bool advance)
    {
        lock (_markGate)
        {
            // Exhaustion reuses a single requested mark, or IO for any other mask,
            // even when already locked. The source stores one Boolean per mark.
            var selected = IsIndividual(mask) ? mask : KernelMarkType.MarkIo;
            foreach (var type in MarkOrder)
                if ((mask & type) != 0 && (_locked & type) == 0)
                {
                    selected = type;
                    break;
                }
            if (advance)
                _marks[Slot(selected)] = unchecked(_marks[Slot(selected)] + 2);
            _locked |= selected;
            return selected;
        }
    }

    internal void Advance(KernelMarkType type)
    {
        lock (_markGate)
            _marks[Slot(type)] = unchecked(_marks[Slot(type)] + 2);
    }

    internal void Unlock(KernelMarkType type)
    {
        lock (_markGate)
            _locked &= ~type;
    }

    private static bool IsIndividual(KernelMarkType type) => type is KernelMarkType.Mark or KernelMarkType.Mark2 or
        KernelMarkType.Mark3 or KernelMarkType.MarkIo or KernelMarkType.MarkAssert;

    private static int Slot(KernelMarkType type) => type switch
    {
        KernelMarkType.Mark => 0,
        KernelMarkType.Mark2 => 1,
        KernelMarkType.Mark3 => 2,
        KernelMarkType.MarkAssert => 4,
        KernelMarkType.MarkIo or KernelMarkType.AllMarks => 3,
        _ => throw new ArgumentOutOfRangeException(nameof(type)),
    };
}

/// <summary>Holds a traversal mark in one or two caller-owned contexts.</summary>
public sealed class KernelMarkLock : IDisposable
{
    /// <summary>Creates an unbound lock that can later be attached to a context.</summary>
    public KernelMarkLock() { }

    /// <summary>Advances and locks the first available mark selected by the mask.</summary>
    public KernelMarkLock(KernelGeometryContext context, KernelMarkType mask = KernelMarkType.AllMarks)
    {
        ArgumentNullException.ThrowIfNull(context);
        FirstContext = context;
        FirstMark = context.Acquire(mask, advance: true);
    }

    /// <summary>Advances and locks a mark in each distinct context.</summary>
    public KernelMarkLock(KernelGeometryContext first, KernelGeometryContext second)
    {
        ArgumentNullException.ThrowIfNull(first);
        ArgumentNullException.ThrowIfNull(second);
        BindPair(first, second, advance: true);
    }

    /// <summary>Gets the first bound context.</summary>
    public KernelGeometryContext? FirstContext { get; private set; }
    /// <summary>Gets the second bound context.</summary>
    public KernelGeometryContext? SecondContext { get; private set; }
    /// <summary>Gets the first bound mark.</summary>
    public KernelMarkType FirstMark { get; private set; }
    /// <summary>Gets the second bound mark.</summary>
    public KernelMarkType SecondMark { get; private set; }

    /// <summary>Advances the bound marks while holding them. A shared context advances once.</summary>
    public void NewMark()
    {
        if (FirstContext is not { } first)
            throw new InvalidOperationException("A traversal mark requires a bound context.");
        first.Advance(FirstMark);
        if (SecondContext is { } second && second != first)
            second.Advance(SecondMark);
    }

    /// <summary>Rebinds just the first context without advancing its newly selected mark.</summary>
    public KernelMarkType SetContext(KernelGeometryContext context, KernelMarkType mask = KernelMarkType.AllMarks)
    {
        ArgumentNullException.ThrowIfNull(context);
        FirstContext?.Unlock(FirstMark);
        FirstContext = context;
        return FirstMark = context.Acquire(mask, advance: false);
    }

    /// <summary>Rebinds both contexts without advancing their newly selected marks.</summary>
    public KernelMarkType SetContext(KernelGeometryContext first, KernelGeometryContext second)
    {
        ArgumentNullException.ThrowIfNull(first);
        ArgumentNullException.ThrowIfNull(second);
        FirstContext?.Unlock(FirstMark);
        if (SecondContext != FirstContext)
            SecondContext?.Unlock(SecondMark);
        BindPair(first, second, advance: false);
        return FirstMark;
    }

    private void BindPair(KernelGeometryContext first, KernelGeometryContext second, bool advance)
    {
        FirstContext = first;
        FirstMark = first.Acquire(KernelMarkType.AllMarks, advance);
        SecondContext = second;
        SecondMark = second == first ? FirstMark : second.Acquire(KernelMarkType.AllMarks, advance);
    }

    /// <summary>Releases the claimed marks and returns this lock to its unbound state.</summary>
    public void Dispose()
    {
        FirstContext?.Unlock(FirstMark);
        SecondContext?.Unlock(SecondMark);
        FirstContext = SecondContext = null;
        FirstMark = SecondMark = KernelMarkType.NoMark;
    }
}
