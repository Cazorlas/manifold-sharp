// paper branch (netstandard2.0 beside net10.0, see PAPER.md): what the net10 sources call that netstandard2.0 lacks,
// taken from RevGen's backport of the same upstream commit. The `Polyfill` package supplies most of it; these are the
// rest. Static extension members (C# 14) attach the missing static methods to the BCL types themselves; on net10.0 the
// BCL's own members exist and always win overload resolution, so the extensions are never bound there.
//
// The stand-in TYPES (Int128, UInt128, PriorityQueue, ReferenceEqualityComparer) sit in namespace ManifoldSharp, where
// every file of this assembly finds them before System's - deliberately on BOTH target frameworks, with no #if, so the
// net10.0 test suite exercises exactly the code that runs on .NET Framework 4.8 inside Revit. PriorityQueue is a
// line-for-line port of .NET's quaternary heap, so dequeue order - ties included - is the BCL's on every runtime.

using System.Numerics;
using System.Runtime.CompilerServices;
using System.Text;

namespace ManifoldSharp;

internal static class NetStandardPolyfills
{
    extension(ArgumentNullException)
    {
        public static void ThrowIfNull(object? argument, [CallerArgumentExpression(nameof(argument))] string? paramName = null)
        {
            if (argument is null) throw new ArgumentNullException(paramName);
        }
    }

    extension(double)
    {
        public static bool IsFinite(double d) => !double.IsNaN(d) && !double.IsInfinity(d);
    }

    extension(Math)
    {
        public static double CopySign(double x, double y)
        {
            long magnitude = BitConverter.DoubleToInt64Bits(x) & long.MaxValue;
            long sign = BitConverter.DoubleToInt64Bits(y) & long.MinValue;
            return BitConverter.Int64BitsToDouble(magnitude | sign);
        }

        /// <summary>The unbiased binary exponent, as .NET's: int.MinValue for 0, int.MaxValue for NaN and infinity.</summary>
        public static int ILogB(double x)
        {
            if (x == 0) return int.MinValue;
            if (double.IsNaN(x) || double.IsInfinity(x)) return int.MaxValue;

            long bits = BitConverter.DoubleToInt64Bits(x);
            int exponent = (int)((bits >> 52) & 0x7FF);
            if (exponent != 0) return exponent - 1023;

            // Subnormal: the exponent is in the leading zeros of the mantissa.
            long mantissa = bits & 0xFFFFFFFFFFFFFL;
            return -1023 - (BitOperations.LeadingZeroCount((ulong)mantissa) - 12);
        }
    }

    extension(BitOperations)
    {
        public static int LeadingZeroCount(ulong value)
        {
            if (value == 0) return 64;
            int count = 0;
            while ((value & 0x8000000000000000UL) == 0)
            {
                value <<= 1;
                count++;
            }
            return count;
        }

        public static int LeadingZeroCount(uint value)
        {
            if (value == 0) return 32;
            return LeadingZeroCount((ulong)value) - 32;
        }

        public static int TrailingZeroCount(ulong value)
        {
            if (value == 0) return 64;
            int count = 0;
            while ((value & 1) == 0)
            {
                value >>= 1;
                count++;
            }
            return count;
        }

        public static int TrailingZeroCount(uint value)
        {
            if (value == 0) return 32;
            return TrailingZeroCount((ulong)value);
        }

        public static int TrailingZeroCount(long value) => TrailingZeroCount((ulong)value);
    }

    extension(Array)
    {
        public static void Fill<T>(T[] array, T value)
        {
            for (int i = 0; i < array.Length; i++) array[i] = value;
        }
    }

    extension(Interlocked)
    {
        public static ulong Add(ref ulong location, ulong value) => (ulong)Interlocked.Add(ref Unsafe.As<ulong, long>(ref location), (long)value);

        public static uint Add(ref uint location, uint value) => (uint)Interlocked.Add(ref Unsafe.As<uint, int>(ref location), (int)value);
    }

    extension(string)
    {
        public static string Create(IFormatProvider provider, FormattableString text) => text.ToString(provider);
    }

    extension(StringBuilder builder)
    {
        public StringBuilder Append(IFormatProvider provider, FormattableString text) => builder.Append(text.ToString(provider));
    }

    extension(BigInteger value)
    {
        /// <summary>The shortest two's-complement length without the sign bit, as .NET's.</summary>
        public long GetBitLength()
        {
            var magnitude = value;
            if (value.Sign < 0) magnitude = -(value + 1);

            long bits = 0;
            while (magnitude > 0)
            {
                magnitude >>= 1;
                bits++;
            }
            return bits;
        }

        public int GetByteCount(bool isUnsigned = false) => BytesOf(value, isUnsigned).Length;

        public bool TryWriteBytes(Span<byte> destination, out int bytesWritten, bool isUnsigned = false, bool isBigEndian = false)
        {
            var bytes = BytesOf(value, isUnsigned);
            if (isBigEndian) Array.Reverse(bytes);
            if (bytes.Length > destination.Length)
            {
                bytesWritten = 0;
                return false;
            }

            bytes.CopyTo(destination);
            bytesWritten = bytes.Length;
            return true;
        }
    }

    extension(ref HashCode hash)
    {
        public void AddBytes(ReadOnlySpan<byte> bytes)
        {
            foreach (byte b in bytes) hash.Add(b);
        }
    }

    private static byte[] BytesOf(BigInteger value, bool isUnsigned)
    {
        var bytes = value.ToByteArray();
        if (isUnsigned && bytes.Length > 1 && bytes[bytes.Length - 1] == 0) Array.Resize(ref bytes, bytes.Length - 1);
        return bytes;
    }
}

/// <summary>
/// .NET 7's <c>Int128</c> for the robust engine's exact predicates: two's complement in two <c>ulong</c>s, wrapping on
/// overflow as .NET's does - a value type, so the engine's <c>stackalloc Int128[]</c> takes it. The predicates keep their
/// values to 126 bits by their own budget (IntPred.cs), so nothing here ever wraps in practice.
/// </summary>
internal readonly struct Int128 : IComparable<Int128>, IEquatable<Int128>
{
    private readonly ulong _upper;
    private readonly ulong _lower;

    internal Int128(ulong upper, ulong lower)
    {
        _upper = upper;
        _lower = lower;
    }

    public static Int128 Zero => default;

    public static implicit operator Int128(long value) => new(value < 0 ? ulong.MaxValue : 0, (ulong)value);

    public static implicit operator Int128(int value) => (long)value;

    public static explicit operator Int128(ulong value) => new(0, value);

    /// <summary>The integer part, as .NET's: a double carries at most 53 significant bits, placed by its exponent.</summary>
    public static explicit operator Int128(double value)
    {
        if (double.IsNaN(value) || double.IsInfinity(value) || Math.Abs(value) >= 1.7014118346046923e38)
            throw new OverflowException($"{value} does not fit a 128-bit integer.");

        double magnitude = Math.Truncate(Math.Abs(value));
        long bits = BitConverter.DoubleToInt64Bits(magnitude);
        int biased = (int)((bits >> 52) & 0x7FF);
        ulong mantissa = (ulong)(bits & 0xFFFFFFFFFFFFFL);
        if (biased != 0) mantissa |= 1UL << 52;
        int exponent = biased - 1075;

        Int128 result;
        if (exponent >= 0)
        {
            result = new Int128(0, mantissa) << exponent;
        }
        else if (exponent <= -64)
        {
            result = Zero;
        }
        else
        {
            result = new Int128(0, mantissa >> -exponent);
        }

        if (value < 0) return -result;
        return result;
    }

    public static explicit operator long(Int128 value) => (long)value._lower;

    public static explicit operator BigInteger(Int128 value)
    {
        var unsigned = (new BigInteger(value._upper) << 64) + new BigInteger(value._lower);
        if (value < Zero) return unsigned - (BigInteger.One << 128);
        return unsigned;
    }

    /// <summary>The same 128 bits read as unsigned, as .NET's explicit conversion does.</summary>
    public static explicit operator UInt128(Int128 value) => new(value._upper, value._lower);

    public static Int128 operator +(Int128 a, Int128 b)
    {
        ulong lower = a._lower + b._lower;
        ulong carry = 0;
        if (lower < a._lower) carry = 1;

        return new Int128(a._upper + b._upper + carry, lower);
    }

    public static Int128 operator -(Int128 a) => new Int128(~a._upper, ~a._lower) + 1;

    public static Int128 operator -(Int128 a, Int128 b) => a + -b;

    /// <summary>The low 128 bits of the product - the same in two's complement whatever the signs.</summary>
    public static Int128 operator *(Int128 a, Int128 b)
    {
        ulong high = MultiplyHigh(a._lower, b._lower);
        ulong lower = a._lower * b._lower;
        high += a._upper * b._lower + a._lower * b._upper;

        return new Int128(high, lower);
    }

    public static Int128 operator <<(Int128 a, int shift)
    {
        shift &= 127;
        if (shift == 0) return a;
        if (shift >= 64) return new Int128(a._lower << (shift - 64), 0);

        return new Int128((a._upper << shift) | (a._lower >> (64 - shift)), a._lower << shift);
    }

    /// <summary>Arithmetic: the sign is carried in.</summary>
    public static Int128 operator >>(Int128 a, int shift)
    {
        shift &= 127;
        if (shift == 0) return a;

        ulong fill = 0;
        if ((long)a._upper < 0) fill = ulong.MaxValue;
        if (shift >= 64) return new Int128(fill, (ulong)((long)a._upper >> (shift - 64)));

        return new Int128((ulong)((long)a._upper >> shift), (a._lower >> shift) | (a._upper << (64 - shift)));
    }

    public static bool operator <(Int128 a, Int128 b) => a.CompareTo(b) < 0;

    public static bool operator >(Int128 a, Int128 b) => a.CompareTo(b) > 0;

    public static bool operator <=(Int128 a, Int128 b) => a.CompareTo(b) <= 0;

    public static bool operator >=(Int128 a, Int128 b) => a.CompareTo(b) >= 0;

    public static bool operator ==(Int128 a, Int128 b) => a._upper == b._upper && a._lower == b._lower;

    public static bool operator !=(Int128 a, Int128 b) => !(a == b);

    public int CompareTo(Int128 other)
    {
        long upper = (long)_upper;
        long otherUpper = (long)other._upper;
        if (upper != otherUpper) return upper < otherUpper ? -1 : 1;
        if (_lower != other._lower) return _lower < other._lower ? -1 : 1;

        return 0;
    }

    public bool Equals(Int128 other) => this == other;

    public override bool Equals(object? obj) => obj is Int128 other && Equals(other);

    public override int GetHashCode() => (_upper, _lower).GetHashCode();

    public override string ToString() => ((BigInteger)this).ToString();

    /// <summary>The high 64 bits of the 128-bit product of two unsigned 64-bit values, in 32-bit halves.</summary>
    private static ulong MultiplyHigh(ulong a, ulong b)
    {
        ulong aLow = (uint)a;
        ulong aHigh = a >> 32;
        ulong bLow = (uint)b;
        ulong bHigh = b >> 32;

        ulong lowLow = aLow * bLow;
        ulong highLow = aHigh * bLow;
        ulong lowHigh = aLow * bHigh;
        ulong highHigh = aHigh * bHigh;

        ulong middle = (lowLow >> 32) + (uint)highLow + (uint)lowHigh;
        return highHigh + (highLow >> 32) + (lowHigh >> 32) + (middle >> 32);
    }
}

/// <summary>.NET 7's <c>UInt128</c>, as far as the robust engine uses it: a magnitude compared against a power of two.</summary>
internal readonly struct UInt128 : IComparable<UInt128>
{
    private readonly ulong _upper;
    private readonly ulong _lower;

    internal UInt128(ulong upper, ulong lower)
    {
        _upper = upper;
        _lower = lower;
    }

    public static implicit operator UInt128(ulong value) => new(0, value);

    public static implicit operator UInt128(uint value) => new(0, value);

    public static explicit operator UInt128(int value) => (UInt128)(Int128)value;

    public static UInt128 operator <<(UInt128 a, int shift)
    {
        shift &= 127;
        if (shift == 0) return a;
        if (shift >= 64) return new UInt128(a._lower << (shift - 64), 0);

        return new UInt128((a._upper << shift) | (a._lower >> (64 - shift)), a._lower << shift);
    }

    public static bool operator <(UInt128 a, UInt128 b) => a.CompareTo(b) < 0;

    public static bool operator >(UInt128 a, UInt128 b) => a.CompareTo(b) > 0;

    public int CompareTo(UInt128 other)
    {
        if (_upper != other._upper) return _upper < other._upper ? -1 : 1;
        if (_lower != other._lower) return _lower < other._lower ? -1 : 1;

        return 0;
    }
}

/// <summary>
/// .NET 6's <c>PriorityQueue</c>, as far as the kernel uses it: the BCL's quaternary min-heap (Arity 4), with its
/// MoveUp / MoveDown tie rules, so the order elements come out - equal priorities included - matches the BCL's.
/// </summary>
internal sealed class PriorityQueue<TElement, TPriority>
{
    private const int Arity = 4;
    private const int Log2Arity = 2;

    private readonly List<(TElement Element, TPriority Priority)> _heap = new();
    private readonly IComparer<TPriority> _comparer;

    public PriorityQueue()
        : this((IComparer<TPriority>?)null)
    {
    }

    public PriorityQueue(IComparer<TPriority>? comparer)
    {
        _comparer = comparer ?? Comparer<TPriority>.Default;
    }

    public int Count => _heap.Count;

    public void Clear() => _heap.Clear();

    public void Enqueue(TElement element, TPriority priority)
    {
        _heap.Add((element, priority));
        int i = _heap.Count - 1;
        while (i > 0)
        {
            int parent = (i - 1) >> Log2Arity;
            if (_comparer.Compare(_heap[i].Priority, _heap[parent].Priority) >= 0) break;
            (_heap[i], _heap[parent]) = (_heap[parent], _heap[i]);
            i = parent;
        }
    }

    public TElement Peek()
    {
        if (_heap.Count == 0) throw new InvalidOperationException("The queue is empty.");
        return _heap[0].Element;
    }

    public TElement Dequeue()
    {
        if (!TryDequeue(out var element, out _)) throw new InvalidOperationException("The queue is empty.");
        return element;
    }

    public bool TryPeek(out TElement element, out TPriority priority)
    {
        if (_heap.Count == 0)
        {
            element = default!;
            priority = default!;
            return false;
        }

        element = _heap[0].Element;
        priority = _heap[0].Priority;
        return true;
    }

    public bool TryDequeue(out TElement element, out TPriority priority)
    {
        if (_heap.Count == 0)
        {
            element = default!;
            priority = default!;
            return false;
        }

        (element, priority) = _heap[0];
        var last = _heap[_heap.Count - 1];
        _heap.RemoveAt(_heap.Count - 1);
        if (_heap.Count == 0) return true;

        _heap[0] = last;
        int i = 0;
        while (true)
        {
            // .NET's MoveDown: the first strictly smallest of up to four children, and stop when the moved node is
            // <= it - the same as scanning the children in order against the running minimum seeded with the node.
            int first = (i << Log2Arity) + 1;
            int end = Math.Min(first + Arity, _heap.Count);
            int smallest = i;
            for (int child = first; child < end; child++)
            {
                if (_comparer.Compare(_heap[child].Priority, _heap[smallest].Priority) < 0) smallest = child;
            }
            if (smallest == i) break;
            (_heap[i], _heap[smallest]) = (_heap[smallest], _heap[i]);
            i = smallest;
        }

        return true;
    }
}

/// <summary>.NET 5's <c>ReferenceEqualityComparer</c>.</summary>
internal sealed class ReferenceEqualityComparer : IEqualityComparer<object?>, System.Collections.IEqualityComparer
{
    public static ReferenceEqualityComparer Instance { get; } = new();

    public new bool Equals(object? x, object? y) => ReferenceEquals(x, y);

    public int GetHashCode(object? obj) => RuntimeHelpers.GetHashCode(obj!);
}
