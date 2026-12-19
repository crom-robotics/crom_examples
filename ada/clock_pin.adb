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

--  The clock of the domain from a program: `ros2 run crom_examples clock_pin_ada [PIN]`.
--
--  It pins the clock as `crom clock pin` does (`system` by default; `sim`, `gazebo
--  [<world>]`), says what it is pinned to, and takes the pin away (D-125). A pin lasts while
--  the daemon of the domain lives: start `talker` first.

with Ada.Command_Line;
with Ada.Exceptions;
with Ada.Text_IO;
with Crom.Clock;

procedure Clock_Pin is
   function Asked return String is
     (if Ada.Command_Line.Argument_Count > 0 then Ada.Command_Line.Argument (1) else "system");
   function Shown (Pin : String) return String is (if Pin = "" then "None" else Pin);
begin
   Crom.Init;
   Crom.Clock.Pin (Asked);
   Ada.Text_IO.Put_Line ("pinned to " & Shown (Crom.Clock.Pinned));
   Crom.Clock.Unpin;
   Ada.Text_IO.Put_Line ("unpinned: " & Shown (Crom.Clock.Pinned));
exception
   when E : others =>
      Ada.Text_IO.Put_Line (Ada.Text_IO.Standard_Error, "clock_pin: " & Ada.Exceptions.Exception_Message (E));
      Ada.Command_Line.Set_Exit_Status (1);
end Clock_Pin;
