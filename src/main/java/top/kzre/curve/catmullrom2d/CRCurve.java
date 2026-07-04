package top.kzre.curve.catmullrom2d;

import top.kzre.curve.bezier2d.ControlPoint;
import top.kzre.curve.bezier2d.Curve;
import top.kzre.curve.bezier2d.Pair;
import top.kzre.curve.bezier2d.Segment;

import java.util.ArrayList;
import java.util.List;

/**
 * Catmull‑Rom 曲线，内部直接存储等价的 Bézier 曲线。
 * 构造时根据控制点序列、闭合标志、张力和参数化类型生成多段三次 Bézier，
 * 之后所有曲线操作均可通过 {@link #getBezierCurve()} 获得 Bézier 曲线，
 * 进而使用 {@code Bezier2D} 的全部功能（求值、求导、弧长、最近点等）。
 */
public final class CRCurve {
    private Curve bezier;          // 等价的三次 Bézier 曲线
    private List<Pair> points;     // 原始控制点（保留，便于后续修改）
    private boolean closed;        // 是否闭合
    private double tension;        // 张力参数 (0, 1]
    private ParamType paramType;   // 参数化方式

    /**
     * 构造一条 Catmull‑Rom 曲线。
     *
     * @param points   控制点列表（至少 2 个）
     * @param closed   是否闭合
     * @param tension  张力，取值范围 (0, 1]，标准值为 0.5
     * @param paramType 参数化类型
     */
    public CRCurve(List<Pair> points, boolean closed, double tension, ParamType paramType) {
        if (points == null || points.size() < 2) {
            throw new IllegalArgumentException("At least 2 control points required");
        }
        if (tension <= 0 || tension > 1) {
            throw new IllegalArgumentException("Tension must be in (0, 1]");
        }
        this.points = new ArrayList<>(points);
        this.closed = closed;
        this.tension = tension;
        this.paramType = paramType;
        this.bezier = buildBezier();       // 构造时即生成 Bézier 表示
    }

    /** 根据当前控制点重新生成内部 Bézier 曲线（使用 Builder 构造 ControlPoint） */
    private Curve buildBezier() {
        int segCount = getSegmentCount();
        List<ControlPoint> anchors = new ArrayList<>();
        for (int i = 0; i < segCount; i++) {
            Segment seg = getBezierSegment(i);
            if (i == 0) {
                ControlPoint start = ControlPoint.builder()
                        .x(seg.getA().getX())
                        .y(seg.getA().getY())
                        .dx2(seg.getB().getX() - seg.getA().getX())
                        .dy2(seg.getB().getY() - seg.getA().getY())
                        .build();
                anchors.add(start);
            }
            ControlPoint end = ControlPoint.builder()
                    .x(seg.getD().getX())
                    .y(seg.getD().getY())
                    .dx1(seg.getC().getX() - seg.getD().getX())
                    .dy1(seg.getC().getY() - seg.getD().getY())
                    .build();
            anchors.add(end);
        }
        return new Curve(anchors, closed);
    }

    /** 计算段数（闭合时等于点数，非闭合时等于点数-1） */
    private int getSegmentCount() {
        int n = points.size();
        return closed ? n : n - 1;
    }

    /**
     * 获取第 idx 段对应的三次 Bézier 段。
     * 内部使用 {@link CatmullRomMath} 进行转换。
     */
    private Segment getBezierSegment(int idx) {
        int n = points.size();
        double[] params = CatmullRomMath.computeParams(points, paramType);

        // 获取相邻四个控制点索引（取模处理闭合）
        int i0 = (idx - 1 + n) % n;
        int i1 = idx;
        int i2 = (idx + 1) % n;
        int i3 = (idx + 2) % n;

        // 非闭合边界处理：两端虚拟点暂时用自身代替（切线为0）
        if (!closed) {
            if (idx == 0) i0 = i1;
            if (idx == n - 2) i3 = i2;
        }

        Pair p0 = points.get(i0);
        Pair p1 = points.get(i1);
        Pair p2 = points.get(i2);
        Pair p3 = points.get(i3);

        return CatmullRomMath.toBezierSegment(
                p0, p1, p2, p3,
                params[i0], params[i1], params[i2], params[i3],
                tension);
    }

    // ---------- 公共 API ----------

    /** 返回内部等价的 Bézier 曲线，供 {@code Bezier2D} 使用 */
    public Curve getBezierCurve() {
        return bezier;
    }

    /** 原始控制点列表（副本） */
    public List<Pair> getPoints() {
        return new ArrayList<>(points);
    }

    public boolean isClosed() { return closed; }
    public double getTension() { return tension; }
    public ParamType getParamType() { return paramType; }

    /** 用另一个 CRCurve 的内容完全替换当前对象 */
    void copyFrom(CRCurve other) {
        this.points = new ArrayList<>(other.points);
        this.closed = other.closed;
        this.tension = other.tension;
        this.paramType = other.paramType;
        this.bezier = other.bezier; // Curve 本身不可变，直接引用即可
    }

    /**
     * 用当前参数重新构建内部 Bézier 曲线，通常用于控制点修改后。
     * 返回一个新的 {@code CRCurve} 实例（不可变风格）。
     */
     CRCurve rebuild() {
        return new CRCurve(points, closed, tension, paramType);
    }

    /**
     * 深拷贝当前曲线，返回一个新的 {@code CRCurve} 对象。
     * 新对象与原对象完全独立，修改控制点不会相互影响。
     *
     * @return 新的 CRCurve 实例
     */
    public CRCurve copy() {
        return new CRCurve(this.points, this.closed, this.tension, this.paramType);
    }
}