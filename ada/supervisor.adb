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

--  A supervisor of other components: `ros2 run crom_examples supervisor_ada`.
--
--  It looks at `relay` without touching it: its life cycle and its cycles (what `crom ps`
--  shows) and the rate of its topic `/relay`, measured without subscribing (what `crom top`
--  shows). Then it takes it out of work and back, asking without waiting and following how
--  it went (what `crom lifecycle set` does). Start `talker` and `relay` first.

with Ada.Command_Line;
with Ada.Exceptions;
with Ada.Strings.Fixed;
with Ada.Strings.Unbounded;
with Ada.Text_IO;
with Crom.Manage;

procedure Supervisor is

   use Ada.Strings.Unbounded;
   use type Crom.Lifecycle_State;

   --  A number with one decimal.
   function One_Decimal (X : Long_Float) return String is
      Tenths : constant Long_Long_Integer := Long_Long_Integer (X * 10.0);
      Whole  : constant String := Ada.Strings.Fixed.Trim (Long_Long_Integer'Image (Tenths / 10), Ada.Strings.Left);
   begin
      return Whole & "." & Ada.Strings.Fixed.Trim (Long_Long_Integer'Image (Tenths mod 10), Ada.Strings.Left);
   end One_Decimal;

   function Said (A : Crom.Manage.Asked_Outcome) return String is
     (if A.Done then "done" else "not done (" & To_String (A.Why) & ")");

   Me      : Crom.Component;
   Seen    : Crom.Manage.Component_View;
   Watch   : Crom.Manage.Topic_Watch;
   View    : Crom.Manage.Topic_View;
   Manager : Crom.Manage.Manager;
   Asked   : Crom.Manage.Asked;
   Found   : Boolean := False;

begin
   Crom.Init;
   Crom.Create (Me, "supervisor");
   --  Until relay runs.
   for Attempt in 1 .. 100 loop
      begin
         Seen := Crom.Manage.Observe (Me, "/relay");
         Found := Seen.Managed and then Seen.State = Crom.Active;
      exception
         when Crom.Argument_Error => null;
      end;
      exit when Found;
      delay 0.1;
   end loop;
   if not Found then
      Ada.Text_IO.Put_Line
        (Ada.Text_IO.Standard_Error, "supervisor: /relay is not running (start talker and relay first)");
      Ada.Command_Line.Set_Exit_Status (1);
      return;
   end if;
   Ada.Text_IO.Put_Line
     ("/relay: active," & Natural'Image (Natural (Seen.Cycles.Length)) & " cycle(s), the first at "
      & One_Decimal
          (if Seen.Cycles.Is_Empty then 0.0 else 1.0 / Long_Float (Seen.Cycles.First_Element.Period))
      & " Hz");
   --  Its topic, between two looks.
   Watch.Create (Me, "/relay");
   View := Watch.Look;
   delay 2.0;
   View := Watch.Look;
   Ada.Text_IO.Put_Line
     ("/relay (topic):" & Natural'Image (View.Writers) & " writer(s), " & One_Decimal (View.Hz) & " per second");
   --  Out of work and back, without waiting; here there is nothing else to do: it waits.
   Manager.Create (Me);
   Manager.Transition ("/relay", Crom.Deactivate, Asked);
   Ada.Text_IO.Put_Line ("deactivate: " & Said (Asked.Wait (5.0)));
   Ada.Text_IO.Put_Line
     ("/relay: " & (if Crom.Manage.Observe (Me, "/relay").State = Crom.Inactive then "inactive" else "not inactive"));
   Manager.Transition ("/relay", Crom.Activate, Asked);
   Ada.Text_IO.Put_Line ("activate: " & Said (Asked.Wait (5.0)));
exception
   when Error : others =>
      Ada.Text_IO.Put_Line (Ada.Text_IO.Standard_Error, "supervisor: " & Ada.Exceptions.Exception_Message (Error));
      Ada.Command_Line.Set_Exit_Status (1);
end Supervisor;
