--  Copyright 2026 Intelligent Robotics Lab
--
--  Licensed under the Apache License, Version 2.0 (the "License");
--  you may not use this file except in compliance with the License.
--  You may obtain a copy of the License at
--
--      http://www.apache.org/licenses/LICENSE-2.0
--
--  Unless required by applicable law or agreed to in writing, software
--  distributed under the License is distributed on an "AS IS" BASIS,
--  WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
--  See the License for the specific language governing permissions and
--  limitations under the License.

--  A component that tells where frames are: `ros2 run crom_examples tf_broadcaster_ada`.
--
--  A planet goes round the origin of `world`, once every twelve seconds or so, and a moon
--  hangs half a metre from it. Fifty times per second the step tells where the planet is, on
--  /tf; where the moon is with respect to the planet never changes, and is told once, on
--  /tf_static. `tf_listener_ada` asks where the moon is, and so can
--  `ros2 run tf2_ros tf2_echo world moon`.

with Ada.Exceptions;
with Ada.Numerics.Long_Elementary_Functions;
with Ada.Text_IO;
with Crom;
with Crom.Tf;

procedure Tf_Broadcaster is

   use Ada.Numerics.Long_Elementary_Functions;

   Component : Crom.Component;
   Frames    : Crom.Tf.Broadcaster;
   Start     : Crom.Time;
   Started   : Boolean := False;

   procedure Step (Cycle : in out Crom.Cycle) is
      Now     : constant Crom.Time := Crom.Now (Cycle);
      Angle   : Long_Float;
      Quarter : constant Long_Float := Ada.Numerics.Pi / 2.0;
   begin
      --  On the clock of the domain, as the stamps: a simulator or a recording sets the pace.
      if not Started then
         Start := Now;
         Started := True;
      end if;
      --  Half a radian per second, two metres from the origin, looking where it goes.
      Angle := 0.5 * Crom.Seconds (Crom."-" (Now, Start));
      Crom.Tf.Send
        (Frames, "world", "planet", Now, Crom.Tf.From_XY_Yaw (2.0 * Cos (Angle), 2.0 * Sin (Angle), Angle + Quarter));
   end Step;

   procedure Run is new Crom.Run_Alone (Step);

   Report : Crom.Run_Report;

begin
   Crom.Init;
   Crom.Create (Component, "tf_broadcaster");
   Crom.Tf.Create (Frames, Component);
   Crom.Tf.Send_Static (Frames, "planet", "moon", Crom.Tf.From_Translation (0.5, 0.0, 0.0));
   Crom.Log_Info (Component, "Telling where the planet and its moon are");
   Run (Component, Crom.Hz (50.0), Report);
exception
   when E : others =>
      Ada.Text_IO.Put_Line (Ada.Text_IO.Standard_Error, "tf_broadcaster: " & Ada.Exceptions.Exception_Message (E));
      raise;
end Tf_Broadcaster;
