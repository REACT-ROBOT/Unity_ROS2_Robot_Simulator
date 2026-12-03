using UnityEngine;
using TMPro;  // ここを追加

public class FpsDisplayTMP : MonoBehaviour
{
    [Tooltip("FPS を表示する TextMeshProUGUI コンポーネント")]
    [SerializeField] private TMP_Text fpsText;
    // または
    // [SerializeField] private TextMeshProUGUI fpsText;

    [Tooltip("FPS 更新間隔（秒）")]
    [SerializeField] private float updateInterval = 0.5f;

    private float elapsed  = 0f;   // 計測した実時間 [s]
    private double lastReal;
    private int   frames   = 0;    // 計測フレーム数
    private float timeLeft;        // 次の更新までの残り時間

    void Start()
    {
        if (fpsText == null)
        {
            Debug.LogError("FpsDisplayTMP: fpsText がアサインされていません。");
            enabled = false;
            return;
        }
        // 明るい床や白いロボットの上でも読めるように、縁取りと背景板を付ける。
        OverlayLabelStyle.Apply(fpsText);
        timeLeft = updateInterval;
    }

    void Update()
    {
        // Time.timeScale に影響されないデルタタイムで計測
        // 実時間の差を自分で取る (unscaledDeltaTime は captureDeltaTime が効いている間
        // 実時間でなくなる)。描画を間引いているフレーム (OnDemandRendering) は数えない。
        double nowReal = Time.realtimeSinceStartupAsDouble;
        float realDelta = lastReal > 0.0 ? (float)(nowReal - lastReal) : 0f;
        lastReal = nowReal;
        timeLeft -= realDelta;
        elapsed  += realDelta;
        if (UnityEngine.Rendering.OnDemandRendering.willCurrentFrameRender) frames++;

        if (timeLeft <= 0f)
        {
            float fps = elapsed > 0f ? frames / elapsed : 0f;
            // TMP_Text でも .text プロパティは同じ
            fpsText.text = $"FPS: {fps:F1}";

            // リセット
            timeLeft = updateInterval;
            elapsed  = 0f;
            frames   = 0;
        }
    }
}
