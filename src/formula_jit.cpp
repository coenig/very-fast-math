//============================================================================================================
// C O P Y R I G H T
//------------------------------------------------------------------------------------------------------------
/// \copyright (C) 2027 Robert Bosch GmbH. All rights reserved.
//============================================================================================================
/// @file

#include "parser.h"
#include "static_helper.h"
#include "term_compound.h"
#include "dat_src_arr.h"
#include <cstdint>
#include <cstring>
#include <exception>
#include <typeinfo>
#include <utility>

#if (defined(__x86_64__) || defined(_M_X64)) && !defined(__ILP32__)
#if defined(_WIN32)
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#define VFM_X64_JIT
#elif defined(__unix__) || defined(__APPLE__)
#include <sys/mman.h>
#define VFM_X64_JIT
#endif
#endif

namespace vfm {
namespace {
thread_local std::exception_ptr pending_exception;

#ifdef VFM_X64_JIT

// Exceptions cannot unwind through generated code. Report them in the upper
// half of RAX instead, and return the float result in EAX otherwise.
template<class Function>
std::uint64_t guarded(const Function& function) noexcept
{
   try {
      const float value = function();
      std::uint32_t bits;
      std::memcpy(&bits, &value, sizeof(bits));
      return bits;
   } catch (...) {
      pending_exception = std::current_exception();
      return std::uint64_t{1} << 32;
   }
}

// Publish code only after the whole expression compiled. Never map writable
// executable pages, and release the mapping with the last owning formula.
std::shared_ptr<void> makeExecutable(const std::vector<uint8_t>& code)
{
   const auto size = code.size();
#ifdef _WIN32
   void* ptr = VirtualAlloc(nullptr, size, MEM_COMMIT | MEM_RESERVE, PAGE_READWRITE);
   if (!ptr) return nullptr;
   std::shared_ptr<void> memory(ptr, [](void* p) { VirtualFree(p, 0, MEM_RELEASE); });
   std::memcpy(ptr, code.data(), size);
   DWORD old;
   if (!VirtualProtect(ptr, size, PAGE_EXECUTE_READ, &old)
       || !FlushInstructionCache(GetCurrentProcess(), ptr, size)) return nullptr;
#else
   void* ptr = mmap(nullptr, size, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
   if (ptr == MAP_FAILED) return nullptr;
   std::shared_ptr<void> memory(ptr, [size](void* p) { munmap(p, size); });
   std::memcpy(ptr, code.data(), size);
   if (mprotect(ptr, size, PROT_READ | PROT_EXEC) != 0) return nullptr;
#endif
   return memory;
}

// Each expression leaves one float in XMM0. Save the left operand on the
// stack while emitting the right, so nested expressions can also call C++.
// RBX keeps the entry stack pointer, so a failed helper can return at once.
class FormulaCompiler
{
public:
   explicit FormulaCompiler(const std::shared_ptr<DataPack>& data) : data_(data) {}

   bool compile(MathStruct& root)
   {
      emit({0xf3, 0x0f, 0x1e, 0xfa}); // endbr64
      emit({0x53, 0x48, 0x89, 0xe3}); // push rbx; mov rbx, rsp
      if (!expression(root, nullptr)) return false;
      emit({0x66, 0x0f, 0x7e, 0xc0}); // movd eax, xmm0 (clears the failure half)
      for (const auto position : exits_) {
         const auto distance = static_cast<std::int32_t>(code_.size() - position - sizeof(std::int32_t));
         std::memcpy(&code_[position], &distance, sizeof(distance));
      }
      emit({0x48, 0x89, 0xdc, 0x5b, 0xc3}); // mov rsp, rbx; pop rbx; ret
      return true;
   }

   bool hasSideEffects() const { return side_effects_; }

   std::shared_ptr<void> finish()
   {
      auto memory = makeExecutable(code_);
      if (memory && random_count_ > MathStruct::rand_var_count) {
         if (MathStruct::rand_vars.size() < static_cast<size_t>(random_count_)) {
            MathStruct::rand_vars.resize(random_count_);
         }
         MathStruct::rand_var_count = random_count_;
      }
      return memory;
   }

private:
   // Like TermMetaCompound::eval, an argument other than a value or variable
   // is evaluated at its first use and reused afterwards. The code has no
   // branches, so the first emitted use is also the first executed one.
   struct Arguments {
      const TermCompound* compound;
      const std::vector<TermPtr>& terms;
      const Arguments* parent;
      std::vector<unsigned> slots; // Stack depth of the cached value, 0 if not cached.
      mutable std::vector<bool> stored;
   };

   static constexpr size_t max_cached_arguments = 128; // Keeps SUB RSP below one page.

   std::shared_ptr<DataPack> data_;
   std::vector<uint8_t> code_;
   std::vector<size_t> exits_;
   unsigned stack_depth_ = 1; // RBX
   int random_count_ = MathStruct::rand_var_count;
   bool side_effects_ = false;

   void emit(std::initializer_list<uint8_t> bytes)
   {
      code_.insert(code_.end(), bytes);
   }

   template<class T>
   void immediate(T value)
   {
      const auto* bytes = reinterpret_cast<const unsigned char*>(&value);
      code_.insert(code_.end(), bytes, bytes + sizeof(value));
   }

   void constant(float value)
   {
      emit({0xb8}); // mov eax, bits
      immediate(value);
      emit({0x66, 0x0f, 0x6e, 0xc0}); // movd xmm0, eax
   }

   bool variable(TermVar& var)
   {
      if (var.isPrivateVariable()) return false;
      const auto name = var.getOptor();
      if (var.isConstVariable() || StaticHelper::stringStartsWith(name, SYMB_REF)) {
         constant(var.eval(data_));
         return true;
      }
      const auto* number = data_->getAddressOfSingleVal(name);
      if (number) {
         emit({0x48, 0xb8}); // mov rax, address
         immediate(number);
         emit({0xf3, 0x0f, 0x10, 0x00}); // movss xmm0, [rax]
      } else {
         const auto* boolean = data_->getAddressOfExternalBool(name);
         const auto* character = data_->getAddressOfExternalChar(name);
         if (!boolean && !character) return false;
         emit({0x48, 0xb8});
         immediate(boolean ? static_cast<const void*>(boolean) : character);
         const uint8_t load = boolean || !std::numeric_limits<char>::is_signed ? 0xb6 : 0xbe;
         emit({0x0f, load, 0x00}); // movzx/movsx eax, byte [rax]
         emit({0xf3, 0x0f, 0x2a, 0xc0}); // cvtsi2ss xmm0, eax
      }
      return true;
   }

   // Floats go to XMM0..XMM2 and the DataPack follows them. A helper failure
   // skips the rest of the formula, so no later side effect can happen.
   template<class... Args>
   void callWithData(std::uint64_t (*function)(Args...))
   {
      constexpr auto data_argument = sizeof...(Args) - 1;
      static_assert(data_argument == 2 || data_argument == 3, "Unsupported helper signature.");
#ifdef _WIN32
      emit({0x49, data_argument == 2 ? uint8_t{0xb8} : uint8_t{0xb9}}); // mov r8/r9, data
#else
      emit({0x48, 0xbf}); // mov rdi, data
#endif
      immediate(data_.get());
      call(function);
      emit({0x48, 0x0f, 0xba, 0xe0, 0x20}); // bt rax, 32
      emit({0x0f, 0x82}); // jc exit
      exits_.push_back(code_.size());
      immediate(std::int32_t{0});
      emit({0x66, 0x0f, 0x6e, 0xc0}); // movd xmm0, eax
   }

   template<class Function>
   void call(Function function)
   {
      // Both ABIs pass the floats in XMM0..XMM2. Align RSP to 16 before
      // CALL and reserve the Windows home space.
      uint8_t space = stack_depth_ % 2 ? 0 : 8;
#ifdef _WIN32
      space += 32;
#endif
      if (space) emit({0x48, 0x83, 0xec, space}); // sub rsp, space
      emit({0x48, 0xb8});
      immediate(function);
      emit({0xff, 0xd0}); // call rax
      if (space) emit({0x48, 0x83, 0xc4, space}); // add rsp, space
   }

   void compare(uint8_t condition)
   {
      // UCOMISS flags include the unordered (NaN) cases used by evalSimple.
      emit({0x0f, 0x2e, 0xc1}); // ucomiss xmm0, xmm1
      emit({0x0f, condition, 0xc0}); // setcc al
      emit({0x0f, 0xb6, 0xc0}); // movzx eax, al
      emit({0xf3, 0x0f, 0x2a, 0xc0}); // cvtsi2ss xmm0, eax
   }

   bool unary(const std::type_info& type)
   {
      if (type == typeid(TermID)) return true;
      if (type == typeid(TermSQRT)) emit({0xf3, 0x0f, 0x51, 0xc0}); // sqrtss
      else if (type == typeid(TermRSQRT)) emit({0xf3, 0x0f, 0x52, 0xc0}); // rsqrtss
      else if (type == typeid(TermAbs)) call(+[](float x) { return std::abs(x); });
      else if (type == typeid(TermNeg)) call(+[](float x) { return x == 0 ? x : -x; });
      else if (type == typeid(TermTrunc)) call(+[](float x) { return std::trunc(x); });
      else if (type == typeid(TermLn)) call(+[](float x) { return std::log(x); });
      else if (type == typeid(TermSin)) call(+[](float x) { return std::sin(x); });
      else if (type == typeid(TermCos)) call(+[](float x) { return std::cos(x); });
      else if (type == typeid(TermTan)) call(+[](float x) { return std::tan(x); });
      else if (type == typeid(TermASin)) call(+[](float x) { return std::asin(x); });
      else if (type == typeid(TermACos)) call(+[](float x) { return std::acos(x); });
      else if (type == typeid(TermATan)) call(+[](float x) { return std::atan(x); });
      else if (type == typeid(TermArrayLength)) {
         callWithData(+[](float x, float, DataPack* data) {
            return guarded([=] { return static_cast<float>(data->getStaticArray(static_cast<int>(x)).size()); });
         });
      } else if (type == typeid(TermMalloc)) {
         side_effects_ = true;
         callWithData(+[](float cells, float, DataPack* data) { return guarded([=] { return TermMalloc::reserve(*data, cells); }); });
      } else if (type == typeid(TermDelete)) {
         side_effects_ = true;
         callWithData(+[](float cells, float, DataPack* data) { return guarded([=] { return TermDelete::release(*data, cells); }); });
      } else if (type == typeid(TermRand)) {
         // Look up the slot at evaluation time: later compilations may grow the vector.
#ifdef _WIN32
         emit({0xba}); // mov edx, slot
#else
         emit({0xbf}); // mov edi, slot
#endif
         immediate(random_count_++);
         call(+[](float x, unsigned slot) {
            if (slot >= MathStruct::rand_vars.size()) {
               Failable::getSingleton()->addError("Compiled random slot was reset. Recompile the formula.");
               return std::numeric_limits<float>::quiet_NaN();
            }
            return std::fmod(MathStruct::rand_vars[slot], x);
         });
      } else return false;
      return true;
   }

   bool binary(const std::type_info& type)
   {
      if (type == typeid(TermPlus)) emit({0xf3, 0x0f, 0x58, 0xc1}); // addss
      else if (type == typeid(TermMinus)) emit({0xf3, 0x0f, 0x5c, 0xc1}); // subss
      else if (type == typeid(TermMult)) emit({0xf3, 0x0f, 0x59, 0xc1}); // mulss
      else if (type == typeid(TermDiv)) emit({0xf3, 0x0f, 0x5e, 0xc1}); // divss
      else if (type == typeid(TermMin)) emit({0xf3, 0x0f, 0x5d, 0xc1}); // minss
      else if (type == typeid(TermMax)) emit({0xf3, 0x0f, 0x5f, 0xc1}); // maxss
      else if (type == typeid(TermMod)) call(+[](float x, float y) { return std::fmod(x, y); });
      else if (type == typeid(TermPow)) call(+[](float x, float y) { return std::pow(x, y); });
      else if (type == typeid(TermLogicEq)) compare(0x94);   // sete
      else if (type == typeid(TermLogicNeq)) compare(0x95);  // setne
      else if (type == typeid(TermLogicSm)) compare(0x92);   // setb
      else if (type == typeid(TermLogicSmEq)) compare(0x96); // setbe
      else if (type == typeid(TermLogicGr)) compare(0x97);   // seta
      else if (type == typeid(TermLogicGrEq)) compare(0x93); // setae
      else if (type == typeid(TermLogicAnd)) {
         call(+[](float x, float y) -> float { return (x && y) != (std::isnan(x) || std::isnan(y)); });
      } else if (type == typeid(TermLogicOr)) {
         call(+[](float x, float y) -> float { return (x || y) != (std::isnan(x) || std::isnan(y)); });
      } else if (type == typeid(TermArray) || type == typeid(TermGetArr)) {
         callWithData(+[](float address, float index, DataPack* data) {
            return guarded([=] { return data->getArrayVal(static_cast<int>(address), static_cast<int>(index)); });
         });
      } else if (type == typeid(TermSetVar)) {
         side_effects_ = true;
         callWithData(+[](float address, float value, DataPack* data) {
            return guarded([=] {
               data->setSingleVal(static_cast<int>(address), value);
               return value;
            });
         });
      } else if (type == typeid(TermPrint)) {
         side_effects_ = true;
         callWithData(+[](float begin, float length, DataPack* data) {
            return guarded([=] { return TermPrint::print(*data, begin, static_cast<int>(length)); });
         });
      } else return false;
      return true;
   }

   static std::int32_t slotOffset(unsigned depth)
   {
      return -8 * static_cast<std::int32_t>(depth - 1); // The value pushed at depth 1 (RBX) is at [rbx].
   }

   bool inlineCompound(TermCompound& compound, const Arguments* args)
   {
      const auto& terms = compound.getTermsJumpIntoCompounds();
      Arguments frame{&compound, terms, args, std::vector<unsigned>(terms.size(), 0), std::vector<bool>(terms.size(), false)};
      std::int32_t space = 0;
      for (size_t i = 0; i < terms.size(); ++i) {
         if (!terms[i]->isTermVal() && !terms[i]->isTermVar()) {
            frame.slots[i] = ++stack_depth_;
            space += 8;
         }
      }
      if (space > static_cast<std::int32_t>(8 * max_cached_arguments)) return false;
      if (space) {
         emit({0x48, 0x81, 0xec}); // sub rsp, space
         immediate(space);
      }
      if (!expression(*compound.getCompoundStructure(), &frame)) return false;
      if (space) {
         emit({0x48, 0x81, 0xc4}); // add rsp, space
         immediate(space);
         stack_depth_ -= space / 8;
      }
      return true;
   }

   // TermMod::eval evaluates the divisor before the dividend.
   bool modulo(const std::vector<TermPtr>& operands, const Arguments* args)
   {
      if (operands.size() != 2 || !expression(*operands[1], args)) return false;
      emit({0x66, 0x0f, 0x7e, 0xc0, 0x50}); // movd eax, xmm0; push rax
      ++stack_depth_;
      if (!expression(*operands[0], args)) return false;
      --stack_depth_;
      emit({0x58, 0x66, 0x0f, 0x6e, 0xc8}); // pop rax; movd xmm1, eax
      return binary(typeid(TermMod));
   }

   bool setArray(const std::vector<TermPtr>& operands, const Arguments* args)
   {
      if (operands.size() != 3 || !expression(*operands[0], args)) return false;
      for (size_t i = 1; i < operands.size(); ++i) {
         emit({0x66, 0x0f, 0x7e, 0xc0, 0x50}); // movd eax, xmm0; push rax
         ++stack_depth_;
         if (!expression(*operands[i], args)) return false;
      }
      stack_depth_ -= 2;
      emit({0x0f, 0x28, 0xd0}); // movaps xmm2, xmm0
      emit({0x58, 0x66, 0x0f, 0x6e, 0xc8}); // pop rax; movd xmm1, eax
      emit({0x58, 0x66, 0x0f, 0x6e, 0xc0}); // pop rax; movd xmm0, eax
      side_effects_ = true;
      callWithData(+[](float address, float index, float value, DataPack* data) {
         return guarded([=] {
            data->setArrayVal(static_cast<int>(address), static_cast<int>(index), value);
            return value;
         });
      });
      return true;
   }

   bool expression(MathStruct& term, const Arguments* args)
   {
      if (auto* value = dynamic_cast<TermVal*>(&term)) {
         constant(value->getValue());
         return true;
      }
      if (auto* var = dynamic_cast<TermVar*>(&term)) return variable(*var);
      if (auto* compound = dynamic_cast<TermCompound*>(&term)) {
         // Only an active call is recursive. A shared sibling or a nested
         // argument can legitimately use the same compound definition.
         for (auto* frame = args; frame; frame = frame->parent) {
            if (frame->compound == compound) return false;
         }
         return inlineCompound(*compound, args);
      }

      const auto& operands = term.getOperands();
      if (operands.empty()) return false;
      if (term.isMetaCompound()) {
         if (!args || !operands[0]->isOverallConstant()) return false;
         const float index = operands[0]->eval(data_);
         if (!(index >= 0 && index < args->terms.size())) return false;
         const auto i = static_cast<size_t>(index);
         const auto slot = args->slots[i];
         if (slot && args->stored[i]) {
            emit({0xf3, 0x0f, 0x10, 0x83}); // movss xmm0, [rbx + slot]
            immediate(slotOffset(slot));
            return true;
         }
         if (!expression(*args->terms[i], args->parent)) return false;
         if (slot) {
            emit({0xf3, 0x0f, 0x11, 0x83}); // movss [rbx + slot], xmm0
            immediate(slotOffset(slot));
            args->stored[i] = true;
         }
         return true;
      }

      const auto& type = typeid(term);
      if (type == typeid(TermSetArr)) return setArray(operands, args);
      if (type == typeid(TermMod)) return modulo(operands, args);
      size_t next = 0;
      if (type == typeid(TermArray)) {
         const auto name = term.getOptor();
         if (!data_->isArrayDeclared(name)) {
            if (name.empty() || name.back() == FILE_ARRAY_DENOTER_SUFFIX) return false;
            data_->addArrayAndOrSetArrayVal(name, -1, 0);
         }
         if (!data_->getAddressOfArray(name) && !data_->getAddressOfFloatArray(name)) return false;
         constant(data_->getAddressOf(name));
      } else {
         if (!expression(*operands[next++], args)) return false;
         if (operands.size() == 1) return unary(type);
      }
      for (; next < operands.size(); ++next) {
         emit({0x66, 0x0f, 0x7e, 0xc0, 0x50}); // movd eax, xmm0; push rax
         ++stack_depth_;
         if (!expression(*operands[next], args)) return false;
         --stack_depth_;
         emit({0x0f, 0x28, 0xc8}); // movaps xmm1, xmm0
         emit({0x58, 0x66, 0x0f, 0x6e, 0xc0}); // pop rax; movd xmm0, eax
         if (!binary(type)) return false;
      }
      return true;
   }
};
#endif
} // namespace

float MathStruct::Assembly::eval() const
{
   const std::uint64_t result = function();
   if (result >> 32) std::rethrow_exception(std::exchange(pending_exception, nullptr));
   const auto bits = static_cast<std::uint32_t>(result);
   float value;
   std::memcpy(&value, &bits, sizeof(value));
   return value;
}

void MathStruct::createAssembly(const std::shared_ptr<DataPack>& d, const std::shared_ptr<FormulaParser>& p, const bool reset)
{
   if (reset) resetAssembly();
   if (assembly_created_ != AssemblyState::unknown) return;
   assembly_created_ = AssemblyState::no;
#ifdef VFM_X64_JIT
   if (!d) {
      Failable::getSingleton()->addError("Cannot compile a formula without a DataPack.");
      return;
   }
   FormulaCompiler compiler(d);
   if (compiler.compile(*this)) {
      auto memory = compiler.finish();
      if (!memory) {
         Failable::getSingleton()->addWarning("Cannot allocate executable memory for formula. Using the interpreter.");
         return;
      }
      assembly_ = std::make_shared<Assembly>(Assembly{d, memory, reinterpret_cast<JITFunc>(memory.get()), compiler.hasSideEffects()});
      assembly_created_ = AssemblyState::yes;
   } else {
      // Compound bodies are shared definitions, not bound to this call's data.
      for (const auto& op : getTermsJumpIntoCompounds()) op->createAssembly(d, p);
   }
#endif
}

bool StaticHelper::isTermAssemblifiable(const std::string& optor, const std::shared_ptr<FormulaParser> parser_raw)
{
#ifdef VFM_X64_JIT
   auto parser = parser_raw ? parser_raw : std::make_shared<FormulaParser>();
   if (parser->getNumParams(optor).empty()) return false;
   auto output_level = parser->getStdOutLevel();
   auto error_level = parser->getStdErrLevel();
   parser->setOutputLevels(ErrorLevelEnum::invalid, ErrorLevelEnum::invalid);
   auto term = parser->termFactoryDummy(optor);
   parser->setOutputLevels(output_level, error_level);
   return term && FormulaCompiler(std::make_shared<DataPack>()).compile(*term);
#else
   return false;
#endif
}
} // namespace vfm
