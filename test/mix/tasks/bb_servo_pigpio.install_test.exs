# SPDX-FileCopyrightText: 2026 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule Mix.Tasks.BbServoPigpio.InstallTest do
  use ExUnit.Case
  import ExUnit.CaptureIO
  import Igniter.Test

  @moduletag :igniter

  test "imports bb_servo_pigpio into .formatter.exs" do
    test_project()
    |> Igniter.compose_task("bb_servo_pigpio.install")
    |> assert_has_patch(".formatter.exs", """
    + |  import_deps: [:bb_servo_pigpio]
    """)
  end

  test "prints a topology snippet for the user to paste" do
    test_project()
    |> Igniter.compose_task("bb_servo_pigpio.install")
    |> assert_has_notice(&String.contains?(&1, "BB.Servo.Pigpio.Actuator"))
  end

  test "the printed joint compiles inside a robot without warnings" do
    %{notices: [notice]} =
      test_project()
      |> Igniter.compose_task("bb_servo_pigpio.install")

    joint = notice_example(notice)

    warnings =
      capture_io(:stderr, fn ->
        Code.eval_string("""
        defmodule InstallNoticeRobot#{System.unique_integer([:positive])} do
          use BB

          topology do
            link :base_link do
        #{joint}
            end
          end
        end
        """)
      end)

    assert warnings == ""
  end

  test "running twice produces no further changes" do
    test_project()
    |> Igniter.compose_task("bb_servo_pigpio.install")
    |> apply_igniter!()
    |> Igniter.compose_task("bb_servo_pigpio.install")
    |> assert_unchanged()
  end

  defp notice_example(notice) do
    notice
    |> String.split("\n")
    |> Enum.drop_while(&(not String.starts_with?(&1, "    ")))
    |> Enum.take_while(&(&1 == "" or String.starts_with?(&1, "    ")))
    |> Enum.join("\n")
  end
end
