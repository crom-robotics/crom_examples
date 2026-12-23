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

--  A component that keeps an eye on the domain from its step: `ros2 run crom_examples lookout_ada`.
--
--  Looking at a domain may take a while (the other machines are asked too), and a step never
--  waits. So a step asks for the view once a second, and a later one takes it when it came:
--
--     50 Hz:   ask what `crom topic list` says, or take the answer; say what changed
--
--      lookout_ada          until Ctrl-C
--      lookout_ada 200      stop after 200 cycles
--
--  Start and stop `talker` meanwhile.

with Ada.Command_Line;
with Ada.Exceptions;
with Ada.Strings.Maps;
with Ada.Strings.Unbounded;
with Ada.Text_IO;
with Crom.Manage;
with Interfaces;

procedure Lookout is

   use Ada.Strings.Maps;
   use Ada.Strings.Unbounded;
   use type Interfaces.Unsigned_64;

   Me      : Crom.Component;
   Manager : Crom.Manage.Manager;
   View    : Crom.Manage.Asked;
   Asked   : Boolean := False;
   Seen    : Unbounded_String;

   procedure Step (C : in out Crom.Cycle) is
      Outcome : Crom.Manage.Asked_Outcome;
   begin
      if not Asked and then Crom.Number (C) mod 50 = 1 then
         Manager.System_View ("topic list", View);
         Asked := True;
      end if;
      if Asked then
         Outcome := View.Get_Outcome;
      end if;
      if not Outcome.Ended then
         --  Nothing yet: a later step looks again.
         return;
      end if;
      Asked := False;
      if not Outcome.Done then
         Ada.Text_IO.Put_Line ("not seen: " & To_String (Outcome.Why));
      elsif Outcome.Told /= Seen then
         --  JSON, for the library of your choice; here, as it comes (its last end of line is that of Put_Line).
         Seen := Outcome.Told;
         Ada.Text_IO.Put_Line ("topics: " & To_String (Trim (Seen, Null_Set, To_Set (ASCII.LF))));
      end if;
      Ada.Text_IO.Flush;
   end Step;

   procedure Run is new Crom.Run_Alone (Step);

   Schedule : Crom.Schedule := Crom.Hz (50.0);
   Report   : Crom.Run_Report;

begin
   Crom.Init;
   for I in 1 .. Ada.Command_Line.Argument_Count loop
      begin
         Schedule.Max_Cycles := Natural'Value (Ada.Command_Line.Argument (I));
         exit when Schedule.Max_Cycles > 0;
      exception
         when Constraint_Error => null;
      end;
   end loop;
   Crom.Create (Me, "lookout");
   Manager.Create (Me);
   Run (Me, Schedule, Report);
exception
   when Error : others =>
      Ada.Text_IO.Put_Line (Ada.Text_IO.Standard_Error, "lookout: " & Ada.Exceptions.Exception_Message (Error));
      Ada.Command_Line.Set_Exit_Status (1);
end Lookout;
