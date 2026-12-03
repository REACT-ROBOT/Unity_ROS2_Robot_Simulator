using System;
using System.Collections;
using System.IO;
using NUnit.Framework;
using TMPro;
using UnityEngine;
using UnityEngine.Rendering;
using UnityEngine.SceneManagement;
using UnityEngine.TestTools;
using UnityEngine.UI;

/// <summary>
/// サイドバーの "Step Pacing" ボタン (StepPacingController): 行が Frame Rate / Physics Rate の
/// 下に作られ、押すたびに catch_up → slow_down → off → catch_up と切り替わり、表示が追従する。
/// </summary>
/// <remarks>
/// 環境変数 SIM_TEST_SCREENSHOT_DIR があり、-batchmode でなく描画デバイスがあるときは、サイドバーを開いた
/// 画面を step_pacing_&lt;mode&gt;.png として残す (見た目の確認用)。
/// </remarks>
public class StepPacingButtonTests
{
    const string k_Scene = "SampleScene";

    [UnityTest]
    public IEnumerator Button_CyclesThroughTheThreeModes_AndShowsTheCurrentOne()
    {
        // シーンは接続先の無い ROS へつなぎに行き、エラーログを出す。
        LogAssert.ignoreFailingMessages = true;
        string modeBefore = SimulationPacer.Mode;
        float timeScaleBefore = Time.timeScale;
        float fixedDeltaBefore = Time.fixedDeltaTime;
        int targetFpsBefore = Application.targetFrameRate;

        yield return SceneManager.LoadSceneAsync(k_Scene, LoadSceneMode.Additive);
        try
        {
            // 行は AfterSceneLoad では作られない (追加読み込みなので): 同じ入口を呼ぶ。
            GameObject row = null;
            for (int i = 0; i < 10 && row == null; i++)
            {
                yield return null;
                row = FindIncludingInactive("SetStepPacing");
                if (row == null && i == 2)
                {
                    InvokeBootstrap(typeof(PhysicsRateController));
                    InvokeBootstrap(typeof(StepPacingController));
                }
            }
            Assert.IsNotNull(row, "the Step Pacing row was not created");

            GameObject physicsRow = FindIncludingInactive("SetPhysicsFreq");
            Assert.IsNotNull(physicsRow, "the Physics Rate row is missing");
            Assert.AreEqual(physicsRow.transform.parent, row.transform.parent);
            Assert.AreEqual(physicsRow.transform.GetSiblingIndex() + 1, row.transform.GetSiblingIndex(),
                "the Step Pacing row should sit right under the Physics Rate row");

            Button button = row.GetComponentInChildren<Button>(true);
            Assert.IsNotNull(button, "the row has no button");
            Assert.IsNull(row.GetComponentInChildren<TMP_InputField>(true), "the input field should be gone");
            StepPacingController controller = row.GetComponent<StepPacingController>();
            Assert.IsNotNull(controller);

            SimulationPacer.TrySetMode("catch_up");
            yield return null;
            yield return null;
            Assert.AreEqual("catch_up", controller.valueText.text);

            yield return OpenSidebar();
            // 行はサイドバーの下のほうにある: 写真に入るよう、行が見える位置まで送る。
            ScrollRect scroll = row.GetComponentInParent<ScrollRect>();
            if (scroll != null && scroll.content != null && scroll.viewport != null)
            {
                Canvas.ForceUpdateCanvases();
                float hidden = scroll.content.rect.height - scroll.viewport.rect.height;
                if (hidden > 0f)
                {
                    float rowBottom = -((RectTransform)row.transform).anchoredPosition.y + ((RectTransform)row.transform).rect.height;
                    float wanted = Mathf.Clamp(rowBottom + 20f - scroll.viewport.rect.height, 0f, hidden);
                    scroll.verticalNormalizedPosition = 1f - wanted / hidden;
                }
                yield return null;
            }
            yield return Shot("catch_up");

            foreach (string expected in new[] { "slow_down", "off", "catch_up" })
            {
                button.onClick.Invoke();
                yield return null;
                yield return null;
                Assert.AreEqual(expected, SimulationPacer.Mode);
                Assert.AreEqual(expected, controller.valueText.text);
                if (expected != "catch_up")
                {
                    yield return Shot(expected);
                }
            }

            // settings / 環境変数など、ボタン以外から変わった値も表示に出る。
            SimulationPacer.TrySetMode("off");
            yield return null;
            yield return null;
            Assert.AreEqual("off", controller.valueText.text);
        }
        finally
        {
            SimulationPacer.TrySetMode(modeBefore);
        }

        yield return SceneManager.UnloadSceneAsync(k_Scene);
        Time.timeScale = timeScaleBefore;
        Time.fixedDeltaTime = fixedDeltaBefore;
        Application.targetFrameRate = targetFpsBefore;
        Time.captureDeltaTime = 0f;
        LogAssert.ignoreFailingMessages = false;
    }

    [Test]
    public void TrySetMode_AcceptsTheThreeNames_AndRejectsOthers()
    {
        string before = SimulationPacer.Mode;
        try
        {
            Assert.IsTrue(SimulationPacer.TrySetMode("slow_down"));
            Assert.AreEqual("slow_down", SimulationPacer.Mode);
            Assert.IsTrue(SimulationPacer.Enabled);
            Assert.IsFalse(SimulationPacer.CatchUpWhenLate);
            Assert.IsTrue(SimulationPacer.TrySetMode(" Catch_Up "));
            Assert.AreEqual("catch_up", SimulationPacer.Mode);
            Assert.IsTrue(SimulationPacer.TrySetMode("off"));
            Assert.AreEqual("off", SimulationPacer.Mode);
            Assert.IsFalse(SimulationPacer.Enabled);
            Assert.IsFalse(SimulationPacer.TrySetMode("fast"));
            Assert.IsFalse(SimulationPacer.TrySetMode(""));
            Assert.IsFalse(SimulationPacer.TrySetMode(null));
            Assert.AreEqual("off", SimulationPacer.Mode, "a rejected value must leave the mode alone");
        }
        finally
        {
            SimulationPacer.TrySetMode(before);
        }
    }

    static GameObject FindIncludingInactive(string name)
    {
        foreach (Transform t in UnityEngine.Object.FindObjectsByType<Transform>(FindObjectsInactive.Include, FindObjectsSortMode.None))
        {
            if (t.name == name)
            {
                return t.gameObject;
            }
        }
        return null;
    }

    static void InvokeBootstrap(Type type)
    {
        var method = type.GetMethod("Bootstrap",
            System.Reflection.BindingFlags.Static | System.Reflection.BindingFlags.NonPublic | System.Reflection.BindingFlags.Public);
        method?.Invoke(null, null);
    }

    // SidebarController は Assembly-CSharp にあり、テストのアセンブリからは型で参照できない。
    static IEnumerator OpenSidebar()
    {
        foreach (MonoBehaviour b in UnityEngine.Object.FindObjectsByType<MonoBehaviour>(FindObjectsInactive.Include, FindObjectsSortMode.None))
        {
            if (b != null && b.GetType().Name == "SidebarController")
            {
                b.SendMessage("ToggleSidebar");
                break;
            }
        }
        double until = Time.realtimeSinceStartupAsDouble + 1.0;
        while (Time.realtimeSinceStartupAsDouble < until)
        {
            yield return null;
        }
    }

    static IEnumerator Shot(string mode)
    {
        string dir = Environment.GetEnvironmentVariable("SIM_TEST_SCREENSHOT_DIR");
        // -batchmode では描画が回らず WaitForEndOfFrame が戻らない。
        if (string.IsNullOrEmpty(dir) || Application.isBatchMode || SystemInfo.graphicsDeviceType == GraphicsDeviceType.Null)
        {
            yield break;
        }
        Directory.CreateDirectory(dir);
        yield return new WaitForEndOfFrame();
        ScreenCapture.CaptureScreenshot(Path.Combine(dir, $"step_pacing_{mode}.png"));
        for (int i = 0; i < 5; i++)
        {
            yield return null;
        }
    }
}
