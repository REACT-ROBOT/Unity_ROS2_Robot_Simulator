using UnityEngine;
using UnityEngine.UI;
using TMPro;

/// <summary>
/// 再生中の刻み方 (SimulationPacer の catch_up / slow_down / off) をサイドバーから
/// 切り替えるボタン。FrameRateController の行を起動時に複製して "Step Pacing" 行を作り、
/// 入力欄をボタンに置き換える (PhysicsRateController と同じ方針: シーンは手で編集しない)。
/// </summary>
/// <remarks>
/// 押すたびに catch_up → slow_down → off → catch_up と回る。実行中に切り替えてよい。
/// 表示は SimulationPacer.Mode を毎フレーム見て合わせるので、settings や環境変数で
/// 決まった値もそのまま出る。
/// </remarks>
public class StepPacingController : MonoBehaviour
{
    static readonly string[] k_Modes = { "catch_up", "slow_down", "off" };

    public TMP_Text valueText;
    string m_Shown;

    [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.AfterSceneLoad)]
    private static void Bootstrap()
    {
        if (Object.FindFirstObjectByType<StepPacingController>(FindObjectsInactive.Include) != null)
        {
            return;
        }
        FrameRateController frameCtl =
            Object.FindFirstObjectByType<FrameRateController>(FindObjectsInactive.Include);
        if (frameCtl == null)
        {
            return;  // GUI の無いシーン (テストなど)
        }

        GameObject row = Object.Instantiate(frameCtl.gameObject, frameCtl.transform.parent);
        row.name = "SetStepPacing";
        // Frame Rate、Physics Rate の下に置く。Physics Rate 行がまだ無ければ Frame Rate の
        // 直下に置き、あとから作られる Physics Rate 行 (Frame Rate の直下に入る) に押し下げられる。
        Transform physicsRow = frameCtl.transform.parent.Find("SetPhysicsFreq");
        Transform above = physicsRow != null ? physicsRow : frameCtl.transform;
        row.transform.SetSiblingIndex(above.GetSiblingIndex() + 1);

        FrameRateController clonedCtl = row.GetComponent<FrameRateController>();
        TMP_InputField input = clonedCtl != null ? clonedCtl.frameRateInput : null;
        if (input == null)
        {
            input = row.GetComponentInChildren<TMP_InputField>(true);
        }
        if (clonedCtl != null)
        {
            Object.DestroyImmediate(clonedCtl);
        }
        if (input == null)
        {
            Debug.LogWarning("[StepPacingController] 複製した行に TMP_InputField が無い");
            Object.Destroy(row);
            return;
        }

        // 見出し。入力欄の外にある最初のラベル。
        TMP_Text titleText = null;
        foreach (TMP_Text label in row.GetComponentsInChildren<TMP_Text>(true))
        {
            if (!label.transform.IsChildOf(input.transform))
            {
                titleText = label;
                break;
            }
        }

        // 入力欄をボタンにする: 背景と文字はそのまま使い、入力の部品だけ外す。
        GameObject buttonObject = input.gameObject;
        TMP_Text valueText = input.textComponent;
        Graphic placeholder = input.placeholder;
        Graphic background = input.targetGraphic;
        Object.DestroyImmediate(input);
        if (placeholder != null)
        {
            placeholder.gameObject.SetActive(false);
        }
        if (valueText == null)
        {
            valueText = buttonObject.GetComponentInChildren<TMP_Text>(true);
        }
        if (valueText == null)
        {
            Debug.LogWarning("[StepPacingController] 複製した入力欄に文字の部品が無い");
            Object.Destroy(row);
            return;
        }
        valueText.gameObject.SetActive(true);
        valueText.raycastTarget = false;
        valueText.alignment = TextAlignmentOptions.Center;

        // 行幅 250 px をラベル 130 / ボタン 120 に配り直す ("slow_down" が収まる幅)。
        if (titleText != null)
        {
            titleText.text = "Step Pacing";
            RectTransform titleRect = titleText.GetComponent<RectTransform>();
            RectTransform buttonRect = buttonObject.GetComponent<RectTransform>();
            if (titleRect != null && buttonRect != null)
            {
                titleRect.sizeDelta = new Vector2(130f, titleRect.sizeDelta.y);
                buttonRect.sizeDelta = new Vector2(120f, buttonRect.sizeDelta.y);
            }
        }

        Button button = buttonObject.AddComponent<Button>();
        if (background == null)
        {
            background = buttonObject.GetComponent<Graphic>();
        }
        button.targetGraphic = background;

        StepPacingController controller = row.AddComponent<StepPacingController>();
        controller.valueText = valueText;
        button.onClick.AddListener(controller.Next);
    }

    /// <summary>次の設定へ切り替える (catch_up → slow_down → off → ...)。</summary>
    public void Next()
    {
        int i = System.Array.IndexOf(k_Modes, SimulationPacer.Mode);
        string next = k_Modes[(i + 1) % k_Modes.Length];
        SimulationPacer.TrySetMode(next);
        Debug.Log($"[StepPacingController] step pacing = {next}");
    }

    void Update()
    {
        string mode = SimulationPacer.Mode;
        if (mode != m_Shown && valueText != null)
        {
            valueText.text = mode;
            m_Shown = mode;
        }
    }
}
