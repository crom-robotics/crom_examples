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


--  The client of the ROS 2 demos, in Ada: `ros2 run crom_examples add_two_ints_client_ada 2 3`.
--
--  One call: it waits for a server, asks, and says the answer.

with Ada.Command_Line;
with Ada.Exceptions;
with Ada.Strings.Fixed;
with Ada.Text_IO;
with Interfaces;
with Crom;
with Crom.Services;
with Example_Interfaces.AddTwoInts_Request;
with Example_Interfaces.AddTwoInts_Response;

procedure Add_Two_Ints_Client is

   package Request renames Example_Interfaces.AddTwoInts_Request;
   package Response renames Example_Interfaces.AddTwoInts_Response;

   package Adders is new Crom.Services
     ("example_interfaces/srv/AddTwoInts",
      Request.Message, Request.Encode, Request.Decode,
      Response.Message, Response.Encode, Response.Decode);

   function Number (Index : Positive; Default : Interfaces.Integer_64) return Interfaces.Integer_64 is
     (if Ada.Command_Line.Argument_Count >= Index
      then Interfaces.Integer_64'Value (Ada.Command_Line.Argument (Index)) else Default);

   Component : Crom.Component;
   Service   : Adders.Client;
   Asked     : constant Request.Message := (a => Number (1, 2), b => Number (2, 3));

begin
   Crom.Init;
   Crom.Create (Component, "add_two_ints_client");
   Adders.Connect (Service, Component, "/add_two_ints");
   declare
      Answer : constant Response.Message := Adders.Ask (Service, Asked, Timeout => 10.0);
   begin
      Ada.Text_IO.Put_Line
        ("Result of add_two_ints: " & Ada.Strings.Fixed.Trim (Interfaces.Integer_64'Image (Answer.sum), Ada.Strings.Left));
   end;
exception
   when E : others =>
      Ada.Text_IO.Put_Line (Ada.Text_IO.Standard_Error, "add_two_ints_client: " & Ada.Exceptions.Exception_Message (E));
      Ada.Command_Line.Set_Exit_Status (1);
end Add_Two_Ints_Client;
